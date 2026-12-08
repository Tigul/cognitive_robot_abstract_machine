# Synchronizing statecharts across processes and frameworks

- Goal: keep copies of a statechart in step across processes as semantic digital
  twin does for worlds, with model updates (nodes added, removed, restructured) and
  state updates (life cycle, observation and last observation of every node). Several
  frameworks share one statechart, so the design works for N peers, not a client and
  a server.
- Every node has a tick owner, which ticks it and alone publishes its state, and every
  composite a structure owner, which alone changes its children (defaulting to its
  tick owner). The protocol knows owners, never "server" and "client" roles.
- Node ids on the wire; indices never leave the process.
- Every message carries the statechart id and its origin, and names the positions of
  other streams (such as the world's) it requires.
- Copies replay the atomic changes recorded below expansion (change blocks), never
  expand a node again.
- Every peer holds the whole structure, its own nodes as real classes and the others'
  as stand-ins.
- Updates travel on the statechart topic (ROS-free part in krrood_synchronization and
  cramph, ROS part in cramph.ros, which nothing else in cramph imports). The action
  stays only for handing a statechart over and for the result.
- Settling within a tick holds among a peer's own nodes; across peers a change arrives
  with the next message. Open: restrict conditions across peers to life cycle states,
  and whether generic-modification-log is in scope.
- Every item is a pull request into cram2/main, opened as a draft from the Tigul fork.
- Items marked api-break describe the break and how to migrate before review, and are
  discussed with the code owners of cramph, giskardpy and semantic digital twin.
- No tracking issue was created: the user's notes rule out subscribing to pull request
  or issue activity.
