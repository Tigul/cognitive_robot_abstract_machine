Branch `human-robot-interaction`, draft PR cram2#1256 (9 commits, pushed to origin at 80074b56b4). Design: Trilium "HRI package (coraplex)".

Plan
- HRI subpackage `coraplex/human_robot_interaction`, every part an imperative verb without `Action` suffix (user decision 2026-12-21): Say, Hear, Ask; later AskWhich, Request, Intent.
- Robot-specific hear subclasses (ROS4HRI LiveSpeech, HSR whisper) and the robot transformations postponed by the user.

Done
- Interpreter + AgreementInterpreter; Hear / HearOnTopic / HearScriptedUtterances; NothingHeard / NothingUnderstood.
- AbstractRobot.speech_recognition_topic and text_to_speech_action_server (Tiago: anonymous speaker topic, /skill/say).
- Say + SayInLog + SayThroughActionServer (ROS4HRI say skill on ActionServerTask); Ask[ContentT] (answer is ask.hearing.content).
- CI setup_workspace.py builds communication_skills, std_skills, chatbot_msgs. PR description updated.
- Docstrings of Interpreter and Hear.understood_utterance say what interpreting and understanding mean.

Next
- CI stays red until the Docker image is rebuilt from main (update_docker); tell the user, never dispatch it on upstream.
- Decide with the user: the Tiago transformation selecting SayThroughActionServer, AskWhich, or the hear subclasses.
