Branch `human-robot-interaction` (no PR yet, nothing committed). Design: Trilium "HRI package (coraplex)".

Plan
- HRI subpackage `coraplex/human_robot_interaction`: primitive acts Say and Hear, then Question, later Request and Intent.
- Robot-specific message subclasses (ROS4HRI LiveSpeech, HSR whisper, real text to speech) postponed by the user.

Done
- Interpretation + Agreement; Hear / HearOnTopic / HearScriptedUtterances; NothingHeard / NothingUnderstood.
- AbstractRobot.speech_recognition_topic (Tiago: /humans/voices/anonymous_speaker/speech).
- Say + SayInLog; shared test helper statechart_of_one_node. Tests, krrood check, ORM, round trips green.

Next
- Question = Say then Hear (an action filling the Hear's topic_name from the robot).
