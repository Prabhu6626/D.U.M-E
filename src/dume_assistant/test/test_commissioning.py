"""Focused Ubuntu/Jazzy regression cases using real messages and in-memory service replies."""
import copy
import unittest
from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import Mock, patch

from controller_manager_msgs.msg import ControllerState
from controller_manager_msgs.srv import ListControllers
from moveit_msgs.msg import AllowedCollisionEntry, AllowedCollisionMatrix, Constraints
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from sensor_msgs.msg import JointState

from dume_assistant import planning
from dume_assistant.safety import ACTUATORS, Safety
from dume_assistant.startup_check import StartupCheck
from dume_assistant.supervisor import Supervisor


class ContactPlanning(unittest.TestCase):
    def setUp(self):
        self.node = Mock()
        with patch.object(planning, 'ActionClient'), patch.object(planning, 'config', return_value=[]):
            self.planner = planning.Planner(self.node)
        self.planner.scene_frame = 'map'
        self.block = 'calibration_block'
        self.planner.registry = {self.block: {'geometry': [
            {'type': 'box', 'size': [.045] * 3, 'xyz': [0., 0., 0.]}
        ]}}
        self.scene = GetPlanningScene.Response()
        self.scene.scene.allowed_collision_matrix = AllowedCollisionMatrix(
            entry_names=['joint_cover', 'bearing', 'bench'],
            entry_values=[AllowedCollisionEntry(enabled=row) for row in
                          ([False, True, False], [True, False, False], [False] * 3)])
        self.node.service.side_effect = self.read_scene

    def read_scene(self, client, request):
        self.assertIsInstance(request, GetPlanningScene.Request)
        return copy.deepcopy(self.scene)

    def test_interrupted_contact_goal_keeps_local_exception(self):
        self.node.action.side_effect = RuntimeError('cancelled')
        with self.assertRaisesRegex(RuntimeError, 'cancelled'):
            self.planner.plan('hand', Constraints(), self.block)
        goal = self.node.action.call_args.args[1]
        matrix = goal.planning_options.planning_scene_diff.allowed_collision_matrix
        i = matrix.entry_names.index(self.block)
        for name in self.planner.touch_links:
            j = matrix.entry_names.index(name)
            self.assertTrue(matrix.entry_values[i].enabled[j])
            self.assertTrue(matrix.entry_values[j].enabled[i])
        self.assertFalse(matrix.entry_values[i].enabled[matrix.entry_names.index('bench')])
        self.assertTrue(matrix.entry_values[0].enabled[1])
        self.assertNotIn(self.block, self.scene.scene.allowed_collision_matrix.entry_names)

        self.node.action.side_effect = None
        self.planner.plan('arm', Constraints())
        next_goal = self.node.action.call_args.args[1]
        self.assertFalse(next_goal.planning_options.planning_scene_diff.allowed_collision_matrix.entry_names)
        self.node.service.assert_called_once()

    def test_recovery_reads_late_attachment_before_detaching(self):
        pending = Future()
        added = []
        self.node.point_in.return_value = SimpleNamespace(x=1.13, y=-.04, z=.837)

        def apply(request):
            body, = request.scene.robot_state.attached_collision_objects
            self.assertFalse(request.scene.world.collision_objects)
            if body.object.operation == body.object.ADD:
                self.assertEqual(body.object.header.frame_id, 'map')
                self.assertAlmostEqual(body.object.pose.position.z, .837)
                self.assertEqual(list(body.object.primitives[0].dimensions), [.045] * 3)
                added.append(body)
                return pending
            self.scene.scene.robot_state.attached_collision_objects = []
            future = Future()
            future.set_result(ApplyPlanningScene.Response(success=True))
            return future

        self.planner.apply.call_async.side_effect = apply

        self.node.wait.side_effect = InterruptedError('stop during scene update')
        with self.assertRaises(InterruptedError):
            self.planner.set_attached(self.block, True)
        self.assertIs(self.planner.pending_attachment, pending)

        def wait(future, timeout):
            if future is pending:
                self.scene.scene.robot_state.attached_collision_objects = added
                future.set_result(ApplyPlanningScene.Response(success=True))
            return future.result()

        self.node.wait.side_effect = wait
        self.planner.set_attached(self.block, False)
        self.planner.set_attached(self.block, False)
        self.assertEqual(self.planner.apply.call_async.call_count, 2)
        self.assertFalse(self.planner.is_attached(self.block))

    def test_uncertain_write_blocks_another_scene_change(self):
        pending = Future()
        self.planner.pending_attachment = pending
        self.node.wait.side_effect = TimeoutError
        with self.assertRaises(TimeoutError):
            self.planner.set_attached(self.block, False)
        self.assertIs(self.planner.pending_attachment, pending)
        self.node.service.assert_not_called()
        self.planner.apply.call_async.assert_not_called()


class GripEvidence(unittest.TestCase):
    def verify(self, samples):
        node = Mock()
        node.contact_stamps.side_effect = lambda target: next(samples).copy()
        with patch('dume_assistant.supervisor.time') as clock:
            clock.monotonic.side_effect = (step * .02 for step in range(100))
            Supervisor.stable_grip(node, 'calibration_block')

    def test_cached_contact_cannot_establish_retention(self):
        from itertools import repeat
        with self.assertRaisesRegex(ValueError, 'not sustained'):
            self.verify(repeat({'thumb': 0, 'index': 0}))

    def test_only_one_continuous_opposed_pair_establishes_retention(self):
        def alternating():
            for step in range(100):
                digit = 'index' if step % 2 else 'middle'
                yield {'thumb': step * 50_000_000, digit: step * 50_000_000}

        with self.assertRaisesRegex(ValueError, 'not sustained'):
            self.verify(alternating())
        self.verify({'thumb': t, 'index': t} for t in range(0, 350_000_000, 50_000_000))


class StoppedStartup(unittest.TestCase):
    def test_readback_confirms_inactive_and_detects_reactivation(self):
        gate = SimpleNamespace(last_switch=None, verify_stop=None, last_try=0.,
                               stop_poll=0., stop_confirmed=0., switched=False,
                               listing=Mock(), switch=Mock(), switch_request=Mock())
        for now, arm_state in [(10., 'inactive'), (11., 'active')]:
            states = [ControllerState(name=c, state=arm_state if c == 'arm_controller' else 'inactive')
                      for c in ACTUATORS]
            gate.verify_stop = Future()
            gate.verify_stop.set_result(ListControllers.Response(controller=states))
            gate.stop_poll = now
            Safety.observe_stop(gate, now)
            if arm_state == 'inactive':
                self.assertTrue(gate.switched)
                gate.switch_request.assert_not_called()
        self.assertFalse(gate.switched)
        gate.switch_request.assert_called_once_with([], ['arm_controller'], False)

    def test_delayed_inactive_readback_is_stale(self):
        reply = Future()
        reply.set_result(ListControllers.Response(controller=[
            ControllerState(name=c, state='inactive') for c in ACTUATORS]))
        gate = SimpleNamespace(last_switch=None, verify_stop=reply, stop_poll=10.,
                               stop_confirmed=0., switched=False, listing=Mock(), switch=Mock())
        Safety.observe_stop(gate, 12.)
        self.assertFalse(gate.switched)
        gate.listing.call_async.assert_called_once()

    def test_probe_requires_complete_finite_joint_feedback(self):
        msg = JointState(name=['left', 'right'], position=[0., 0.], velocity=[0., 0.])
        msg.header.stamp.sec = 2
        probe = SimpleNamespace(joints=set(msg.name), clock_ns=2_100_000_000,
                                joint_feedback=(10., msg))
        self.assertTrue(StartupCheck.joint_result(probe, 10.1)[0])
        msg.velocity = [float('nan'), 0.]
        ok, detail = StartupCheck.joint_result(probe, 10.1)
        self.assertFalse(ok)
        self.assertEqual(detail['missing_or_nonfinite'], ['left'])
        msg.velocity = [0.]
        self.assertFalse(StartupCheck.joint_result(probe, 10.1)[0])
        msg.velocity = [0., 0.]
        self.assertFalse(StartupCheck.joint_result(probe, 11.)[0])
