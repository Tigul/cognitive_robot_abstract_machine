Branch `human-robot-interaction`, draft PR cram2#1256 (5 commits, pushed to origin). Design: Trilium "HRI package (coraplex)".

Plan
- HRI subpackage `coraplex/human_robot_interaction`, every part an imperative verb without `Action` suffix (user decision 2026-12-21): Say, Hear, Ask; later AskWhich, Request, Intent.
- Robot-specific message subclasses (ROS4HRI LiveSpeech, HSR whisper, real text to speech) and their robot transformations postponed by the user.

Done
- Interpretation + Agreement; Hear / HearOnTopic / HearScriptedUtterances; NothingHeard / NothingUnderstood.
- AbstractRobot.speech_recognition_topic (Tiago: /humans/voices/anonymous_speaker/speech).
- Say + SayInLog; Say.from_robot / Hear.from_robot (HearOnTopic reads robot.speech_recognition_topic).
- Ask[ContentT] (Say then Hear; say_type / hear_type set by ConfigurationTransformation). Tests, krrood check, ORM, round trips green.
- Committed in 5 commits (robot topic, interpretation, hear, say, ask) and opened draft PR #1256.

Next
- Renamed AskAction → Ask, questions.py → asking.py (uncommitted; 32 HRI tests green, krrood check clean). Commit, push and update the PR description once the user agrees.
- Decide with the user: AskWhich (EQL candidates, spoken names) or the robot-specific subclasses.
