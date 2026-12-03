# Plan state in FIWARE

Shows the plans coraplex runs on a Grafana dashboard, through the FIWARE context broker
Orion-LD.

```
PlanStatePublishing ──ROS 2 /coraplex/plan_state──▶ Orion-LD (DDS bridge)
                                                       │ entity urn:ngsi-ld:RobotPlan:coraplex,
                                                       │ attribute planState
                                                       ▼
                                           TimescaleDB (TRoE history) ──▶ Grafana
```

## Run

1. Set the ROS domain the plans run on in `orionld.json` (`dds.ddsmodule.dds.domain`)
   and in `docker-compose.yml` (`ROS_DOMAIN_ID` of `plan-state-type-announcer`). Both
   default to 4.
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
`curl localhost:1026/ngsi-ld/v1/entities/urn:ngsi-ld:RobotPlan:coraplex` returns the
latest state, and `/ngsi-ld/v1/temporal/entities/urn:ngsi-ld:RobotPlan:coraplex` returns
its history.

## What is published

Every change of the plan's statechart publishes one `diagnostic_msgs/DiagnosticArray`:

- The first status is named `plan`. Its message is `RUNNING`, `SUCCEEDED` or `FAILED`.
- Each following status is one node, named by its unique name. Its message is the
  node's life cycle state, and its value `observation` is what the node observes.

## Why the type announcer

Orion-LD's DDS bridge runs Fast DDS 3. It cannot read the message type that a Fast DDS 2
publisher such as ROS 2 Jazzy sends, so it would leave `planState` as `uninitialized`.
The `plan-state-type-announcer` service is a ROS 2 Kilted node that only offers the
type. Once the bridge has learned the type from it, it reads the messages of the Jazzy
publishers too. This was tested with both `rmw_fastrtps_cpp` and `rmw_cyclonedds_cpp`.
