# Human detection and following

Enable people:=true to run OpenCV's standard HOG people detector on every fourth synchronized frame. A single box with sufficient valid torso depth generates a camera-frame candidate. Multiple boxes or missing depth suppress new observations. The initial world contains no human actor. Use a documented recorded sensor fixture or an explicitly injected simulated candidate for the corresponding test.

Follow me explicitly authorizes following the single visible candidate for the current action. The supervisor stows the arm, observes map-frame position, checks for discontinuous displacement and requests short Nav2 goals up to 0.45 m ahead. The following_distance parameter defaults to 1.4 m. Once within the stand-off band it waits. The look at me command uses pan/tilt planning to face the candidate.

Loss of fresh observations, a target jump, failure to transform to map, approaching inside the distance threshold, cancellation or the stop latch ends motion. A new follow request is needed to select a reacquired target. Automatic identity-based reacquisition and occlusion reidentification remain planned. Basic detection uses no face identity, enrollment or biometrics.

An independent candidate-distance input can latch a stop at a camera-centred range below 0.75 m. Camera coverage, classification errors and blind areas limit this software signal. Following authorization does not authorize touch or delivery to a person's body. HOG performance, trajectory response and stopping distance require Ubuntu validation.
