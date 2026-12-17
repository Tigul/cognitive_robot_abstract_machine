Branch `human-robot-interaction`, draft PR cram2#1256 (5 commits, pushed to origin). Design: Trilium "HRI package (coraplex)".

Plan
- HRI subpackage `coraplex/human_robot_interaction`: Say, Hear, AskAction; later WhichQuestion, Request, Intent.
- Robot-specific message subclasses (ROS4HRI LiveSpeech, HSR whisper, real text to speech) and their robot transformations postponed by the user.

Done
- Interpretation + Agreement; Hear / HearOnTopic / HearScriptedUtterances; NothingHeard / NothingUnderstood.
- AbstractRobot.speech_recognition_topic (Tiago: /humans/voices/anonymous_speaker/speech).
- Say + SayInLog; Say.from_robot / Hear.from_robot (HearOnTopic reads robot.speech_recognition_topic).
- AskAction[ContentT] (Say then Hear; say_type / hear_type set by ConfigurationTransformation). Tests, krrood check, ORM, round trips green.
- Committed in 5 commits (robot topic, interpretation, hear, say, ask) and opened draft PR #1256.

Next
- Decide with the user: WhichQuestion (EQL candidates, spoken names) or the robot-specific subclasses.
