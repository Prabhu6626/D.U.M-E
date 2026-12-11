"""Append-only teaching captures with atomic finalization and a strict reader."""
import json
import math
import os
from pathlib import Path
import re
import threading
import uuid

class Dataset:
    VERSION=1

    def __init__(self,root):
        self.root=Path(root).expanduser()
        self.root.mkdir(parents=True,exist_ok=True)
        self.lock=threading.RLock()
        self.stream=None
        self.paused=False
        self.last_saved=None

    def start(self,label):
        with self.lock:
            if self.stream: raise ValueError('A recording is already open')
            if not re.fullmatch(r'[a-z0-9_-]{1,48}',label): raise ValueError('Invalid task name')
            self.session=label+'-'+uuid.uuid4().hex[:12]
            self.folder=self.root/(self.session+'.partial')
            self.folder.mkdir()
            self.stream=(self.folder/'samples.jsonl').open('x')
            self.meta={'schema':self.VERSION,'id':self.session,'task':label,'units':'SI','samples':0,
                       'segments':1,'start_ns':None,'end_ns':None,'commands':[]}
            self.paused=False
            self.last_ns=None
            self.image_ref=None
            return self.session

    def pause(self,paused):
        with self.lock:
            if not self.stream: raise ValueError('No recording')
            if self.paused and not paused: self.meta['segments']+=1
            self.paused=paused

    def command(self,text,stamp):
        with self.lock:
            if self.stream: self.meta['commands'].append({'stamp_ns':stamp,'text':text})

    def image(self,stamp,jpeg):
        with self.lock:
            if not self.stream or self.paused: return
            directory=self.folder/'rgb'
            directory.mkdir(exist_ok=True)
            filename=f'{stamp}.jpg'
            (directory/filename).write_bytes(jpeg)
            self.image_ref={'stamp_ns':stamp,'path':'rgb/'+filename}

    def append(self,sample):
        with self.lock:
            if not self.stream or self.paused: return
            ns=sample['stamp_ns']
            if self.last_ns is not None and ns<=self.last_ns:
                self.paused=True
                self.meta['clock_discontinuity']=True
                return
            if self.last_ns is None: self.meta['start_ns']=ns
            self.last_ns=ns
            sample['segment']=self.meta['segments']
            if self.image_ref and 0<=ns-self.image_ref['stamp_ns']<=600_000_000: sample['rgb']=self.image_ref
            self.stream.write(json.dumps(sample,allow_nan=False,separators=(',',':'))+'\n')
            self.stream.flush()
            self.meta['samples']+=1
            self.meta['end_ns']=ns

    def finish(self,outcome):
        with self.lock:
            if not self.stream: raise ValueError('No recording')
            self.meta['outcome']=outcome
            with (self.folder/'metadata.json').open('w') as f:
                json.dump(self.meta,f,indent=2,allow_nan=False)
                f.flush()
                os.fsync(f.fileno())
            self.stream.flush()
            os.fsync(self.stream.fileno())
            self.stream.close()
            self.stream=None
            self.folder.rename(self.root/self.session)
            self.last_saved=self.session
            return self.session

    def read(self,label):
        if not re.fullmatch(r'[a-z0-9_-]{1,64}',label): raise ValueError('Invalid recording name')
        path=self.root/label
        if not (path/'metadata.json').is_file():
            matches=[p for p in self.root.glob(label+'-*') if (p/'metadata.json').is_file() and not p.name.endswith('.partial')]
            if len(matches)!=1: raise ValueError('Specify one complete, unique recording ID')
            path=matches[0]
        meta=json.loads((path/'metadata.json').read_text())
        if meta['schema']!=self.VERSION or meta.get('clock_discontinuity') or meta['segments']!=1:
            raise ValueError('Replay requires a continuous schema-1 segment')
        if meta['outcome']=='failure': raise ValueError('Failed demonstrations are observation-only')
        if not 2<=meta['samples']<=3600: raise ValueError('Replay accepts 2–3600 samples')
        samples=[json.loads(line) for line in (path/'samples.jsonl').read_text().splitlines()]
        if len(samples)!=meta['samples']: raise ValueError('Incomplete recording')
        return samples
