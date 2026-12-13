# Plan state in FIWARE

Shows the plans coraplex runs on a Grafana dashboard, through coraine, the NGSI-LD
context broker of the ARISE framework and successor of Orion-LD.

```
PlanStatePublishing ──ROS 2 /coraplex/plan_state──▶ coraine (DDS bridge)
                                                      │ entity urn:ngsi-ld:RobotPlan:coraplex,
                                                      │ attribute planState
                                                      ▼
                                          TimescaleDB (TRoE history) ──▶ Grafana
```

## Run

1. Set the ROS domain the plans run on in `dds.json` (`dds.ddsmodule.dds.domain`) and in
   `docker-compose.yml` (`ROS_DOMAIN_ID` of `plan-state-type-announcer`). Both default
   to 4.
2. `docker compose up -d` in this directory.
3. Run plans with the extension:
   ```python
   executor = KinematicallySimulatedPlanExecutor(
       context=context, ros_node=node, extensions=[PlanStatePublishing()]
   )
   ```
   The same works for every `PlanExecutor` that has a `ros_node`, the
   `RealRobotPlanExecutor` included.
4. Open <http://localhost:3000/d/coraplex-plan-state>. Log in as `admin`/`admin` to edit.

The broker is reachable at <http://localhost:1026>. For example,
`curl 'localhost:1026/ngsi-ld/v1/entities/urn:ngsi-ld:RobotPlan:coraplex?local=true'`
returns the latest state, `/ngsi-ld/v1/temporal/entities/urn:ngsi-ld:RobotPlan:coraplex`
its history, and `/admin/bridges/dds/inventory` the topics and types the bridge sees.

## What is published

Every change of the plan's statechart publishes one `diagnostic_msgs/DiagnosticArray`:

- The first status is named `plan`. Its message is `RUNNING`, `SUCCEEDED` or `FAILED`.
- Each following status is one node, named by its unique name. Its message is the
  node's life cycle state. Its values are what the node observes (`observation`),
  whether it is an `action`, a `task` or a `monitor` (`kind`), the node holding it
  (`parent`), the action it belongs to (`action`), the nodes its conditions read
  (`depends_on`) and, for an action, its `parameters`.

The dashboard shows the innermost actions running now with their parameters, the
steps of those actions and the monitors as tiles, the statechart as a graph colored by
life cycle state, and the actions over time.

The broker only receives what a publisher sends after it has discovered it, about a
second after the publisher appears. Of what was sent before, only the latest state
arrives.

## Why the type announcer

coraine's DDS bridge runs Fast DDS 3. It cannot read the message type that a Fast DDS 2
publisher such as plain ROS 2 Jazzy sends, so it would leave `planState` as
`uninitialized`. The `plan-state-type-announcer` service is a Vulcanexus Jazzy node,
which runs Fast DDS 3, that only offers the type. Once the bridge has learned the type
from it, it reads the messages of plain Jazzy publishers too. This was tested with both
`rmw_fastrtps_cpp` and `rmw_cyclonedds_cpp`. The broker forgets the type when it
restarts, so the announcer keeps running.

Plans run on Vulcanexus itself need no announcer.
