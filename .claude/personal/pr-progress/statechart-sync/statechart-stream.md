## statechart-sync/statechart-stream: the ROS-free statechart stream
No PR yet. Branch from statechart-sync/synchronizer-ros-base 7729386684 (stacked on #1107), main checkout. Plan item statechart-stream; the ROS PR statechart-synchronizer follows on top.
2026-12-01, user: split the statechart synchronizer into two stacked PRs, this ROS-free one first; stack on #1107.
Plan:
1. Failing tests: krrood_synchronization_test (required positions read from a received message; a participant caught up with its own publications and applied ones; held-back messages released in order once caught up) and cramph_test (statechart id in document and structure copy; made vs received blocks; publisher sends made blocks and changed states after a tick, nothing when unchanged, never received blocks, origin model_id is the statechart id, required positions from the given participants; follower applies block then states, ignores other statecharts, holds back, applies once; publisher -> json -> follower follows a choosing node).
2. krrood_synchronization: Message.required_positions, MessageField.REQUIRED_POSITIONS, ReceivedMessage.required_positions; StreamParticipant (contained_positions moves here from TopicSynchronizer, has_caught_up_with); HeldBackMessages.
3. cramph: Statechart.statechart_id; StatechartChangeBlock.was_received set when a received block is applied; new module with StatechartUpdate, StatechartPublisher (TickingExecutorExtension, abstract publish), StatechartFollower.
4. Docs; tests (krrood_synchronization_test, cramph_test, giskardpy motion statechart, ROS feedback tests); draft PR stacked on #1107.
Next: step 1.
