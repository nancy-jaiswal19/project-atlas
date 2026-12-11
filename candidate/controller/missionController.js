/**
 * PROJECT ATLAS — Level 2 Optimized Mission Controller (ATLAS-6R)
 */
export async function runMission(tools, context = {}) {
  const env = tools.scanEnvironment().data;
  const state = tools.getRobotState().data;

  const targetObj =
    env.objects?.find((o) => o.id === 'EM-01') || env.objects?.[0];
  const dest =
    env.destination ||
    env.platforms?.find((p) => p.id === 'station_b' || p.role === 'target');

  if (!targetObj || !dest) {
    throw new Error('Target object EM-01 ya destination environment mein nahi mila.');
  }

  // 1. Grasp EM-01 with bounded-noise & GRIPPER_SLIP_FAULT recovery
  graspWithRetry(tools, targetObj.id, 3);

  // 2. Re-scan destination B (handles +40mm Y shift in soak_test_fault)
  const freshEnv = tools.scanEnvironment().data;
  const liveDest = freshEnv.destination || dest;
  const destPos = liveDest.position || liveDest.center;
  const [bx, by, bz] = destPos;

  // Compact 75mm approach & 25mm release height (safely <= 45mm drop limit)
  const placeApproachPose = { position: [bx, by, bz + 0.075], yaw: 0 };
  const releasePose = { position: [bx, by, bz + 0.025], yaw: 0 };

  // 3. Navigate with minimum-joint-travel collision-free plan
  navigateSafely(tools, placeApproachPose, freshEnv.obstacles || []);

  // 4. Linear descent, release, and compact retract
  const lowerRes = tools.moveToPose(releasePose, { mode: 'linear', speedScale: 0.85 });
  if (!lowerRes.ok) throw new Error(`Lower to release failed: ${lowerRes.message}`);

  const openRes = tools.openGripper();
  if (!openRes.ok) throw new Error(`Open gripper failed: ${openRes.message}`);

  tools.moveToPose(placeApproachPose, { mode: 'linear', speedScale: 1.0 });

  return {
    controller: 'level-02-atlas-optimized-controller',
    scenarioId: env.scenarioId,
    seed: context.seed ?? env.seed,
    initialTcp: state.endEffectorPose.position,
    missionStatus: tools.getMissionStatus().data,
  };
}

function graspWithRetry(tools, objectId, maxAttempts = 3) {
  for (let attempt = 1; attempt <= maxAttempts; attempt++) {
    const env = tools.scanEnvironment().data;
    const poseRes = tools.getObjectPose(objectId);
    if (!poseRes.ok) throw new Error(`Pose read failed: ${poseRes.message}`);

    const { position, yaw = 0 } = poseRes.data;
    const [x, y, z] = position;

    const approachPose = { position: [x, y, z + 0.075], yaw };
    const graspPose = { position: [x, y, z], yaw };

    navigateSafely(tools, approachPose, env.obstacles || []);

    const downRes = tools.moveToPose(graspPose, { mode: 'linear', speedScale: 0.85 });
    if (!downRes.ok) throw new Error(`Grasp descent failed: ${downRes.message}`);

    const closeRes = tools.closeGripper();
    const inspectRes = tools.inspectGripper();
    const gData = inspectRes.data || {};

    const isHolding =
      closeRes.ok &&
      closeRes.code !== 'GRIPPER_SLIP_FAULT' &&
      gData.open !== true &&
      gData.isOpen !== true;

    if (isHolding) {
      const liftRes = tools.moveToPose(approachPose, { mode: 'linear', speedScale: 1.0 });
      if (!liftRes.ok) throw new Error(`Lift failed: ${liftRes.message}`);
      return;
    }

    tools.openGripper();
    tools.moveToPose(approachPose, { mode: 'linear', speedScale: 1.0 });
  }

  throw new Error(`Failed to grasp ${objectId} after ${maxAttempts} attempts.`);
}

function navigateSafely(tools, targetPose, obstacles) {
  const state = tools.getRobotState().data;
  const startJoints = state.joints;
  const startPos = state.endEffectorPose.position;
  const endPos = targetPose.position;
  const yaw = targetPose.yaw ?? 0;

  const midX = (startPos[0] + endPos[0]) / 2;
  const midY = (startPos[1] + endPos[1]) / 2;
  const highSafeZ = Math.max(startPos[2], endPos[2], 0.56);

  const obsList = (obstacles || []).map((obs) => {
    const pos = obs.position || obs.center || [0.45, 0, 0];
    const hx =
      obs.halfExtents?.[0] ??
      (obs.size?.[0] ? obs.size[0] / 2 : obs.radius ?? 0.08);
    const hy =
      obs.halfExtents?.[1] ??
      (obs.size?.[1] ? obs.size[1] / 2 : obs.radius ?? 0.08);
    return { x: pos[0], y: pos[1], hx, hy };
  });

  const candidateRoutes = [
    // 1. Direct 1-command path
    [targetPose],

    // 2. Mid-height corridor arcs (threads between lower baffles & overhead ducts)
    ...[0.40, 0.44, 0.48, 0.52].map((zMid) => [
      { position: [midX, midY, zMid], yaw },
      targetPose,
    ]),

    // 3. Compact 2-waypoint over-wall arcs
    ...[0.66, 0.72, 0.78, 0.84].map((zHigh) => [
      { position: [midX, midY, zHigh], yaw },
      targetPose,
    ]),

    // 4. 3-waypoint high over-wall trajectories (keeps forearm above 0.42m barrier)
    ...[0.72, 0.78, 0.84].map((zHigh) => [
      { position: [startPos[0], startPos[1], zHigh], yaw },
      { position: [midX, midY, zHigh], yaw },
      { position: [endPos[0], endPos[1], zHigh], yaw },
      targetPose,
    ]),

    // 5. Inner/Outer X-corridor 2-point detours (bypasses tall pillars & inner racks)
    ...[0.24, 0.28, 0.32, 0.58, 0.64, 0.68].flatMap((detourX) => [
      [
        { position: [detourX, startPos[1], highSafeZ], yaw },
        { position: [detourX, endPos[1], highSafeZ], yaw },
        targetPose,
      ],
      [
        { position: [detourX, startPos[1], 0.44], yaw },
        { position: [detourX, endPos[1], 0.44], yaw },
        targetPose,
      ],
    ]),
  ];

  // 6. Dynamic obstacle-specific left (+Y) and right (-Y) bypasses
  for (const obs of obsList) {
    for (const margin of [0.16, 0.22, 0.28]) {
      const leftY = obs.y + obs.hy + margin;
      const rightY = obs.y - obs.hy - margin;
      const passX = Math.max(obs.x, 0.44);

      candidateRoutes.push(
        [
          { position: [passX, leftY, 0.46], yaw },
          targetPose,
        ],
        [
          { position: [passX, rightY, 0.46], yaw },
          targetPose,
        ],
        [
          { position: [startPos[0], startPos[1], highSafeZ], yaw },
          { position: [passX, leftY, highSafeZ], yaw },
          { position: [endPos[0], endPos[1], highSafeZ], yaw },
          targetPose,
        ],
        [
          { position: [startPos[0], startPos[1], highSafeZ], yaw },
          { position: [passX, rightY, highSafeZ], yaw },
          { position: [endPos[0], endPos[1], highSafeZ], yaw },
          targetPose,
        ]
      );
    }
  }

  // Evaluate all valid collision-free plans and pick the lowest joint-travel path
  let bestPlan = null;
  let bestCost = Infinity;

  for (const route of candidateRoutes) {
    const evaluated = validateRoute(tools, startJoints, route);
    if (evaluated && evaluated.cost < bestCost) {
      bestPlan = evaluated.joints;
      bestCost = evaluated.cost;
      // Early-exit if direct 1-command route is collision-free
      if (route.length === 1) break;
    }
  }

  if (bestPlan) {
    for (const joints of bestPlan) {
      const moveRes = tools.moveJoints(joints, { speedScale: 1.0 });
      if (!moveRes.ok) {
        throw new Error(`Move execution failed: ${moveRes.message}`);
      }
    }
    return;
  }

  throw new Error('No collision-free path found to target pose.');
}

function validateRoute(tools, initialJoints, waypoints) {
  let prevJoints = initialJoints;
  const plannedJoints = [];
  let cost = 0;

  for (const wp of waypoints) {
    const ikRes = tools.solveIK(wp, { seedJoints: prevJoints });
    if (!ikRes.ok || !ikRes.data?.joints) return null;

    const nextJoints = ikRes.data.joints;
    const colRes = tools.checkCollision({
      fromJoints: prevJoints,
      toJoints: nextJoints,
    });

    if (!colRes.ok) return null;

    const cData = colRes.data || {};
    if (cData.colliding === true) {
      return null;
    }

    for (let i = 0; i < nextJoints.length; i++) {
      cost += Math.abs(nextJoints[i] - prevJoints[i]);
    }
    // Slight tie-breaker penalty per waypoint for 0.15s command settle overhead
    cost += 0.15;

    plannedJoints.push(nextJoints);
    prevJoints = nextJoints;
  }

  return { joints: plannedJoints, cost };
}

export default runMission;