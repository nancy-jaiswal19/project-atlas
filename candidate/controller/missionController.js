/**
 * PROJECT ATLAS — Level 1 Mission Controller (ATLAS-6R)
 */
export async function runMission(tools, context = {}) {
  const env = tools.scanEnvironment().data;
  const state = tools.getRobotState().data;

  // 1. Dynamically target object (EM-01) aur destination station B dhundo
  const targetObj =
    env.objects?.find((o) => o.id === 'EM-01') || env.objects?.[0];
  const dest =
    env.destination ||
    env.platforms?.find((p) => p.id === 'station_b' || p.role === 'target');

  if (!targetObj || !dest) {
    throw new Error('Target object EM-01 ya destination environment mein nahi mila.');
  }

  // 2. EM-01 tak collision-free path se jao aur slip retry ke saath grasp karo
  graspWithRetry(tools, targetObj.id, 3);

  // 3. Destination B ki latest position lo (soak_test_fault mein +40mm Y shift hota hai)
  const freshEnv = tools.scanEnvironment().data;
  const liveDest = freshEnv.destination || dest;
  const destPos = liveDest.position || liveDest.center;
  const [bx, by, bz] = destPos;

  // Safe release height: surface se ~30mm upar (limit <= 45mm)
  const releasePose = { position: [bx, by, bz + 0.03], yaw: 0 };
  const placeApproachPose = { position: [bx, by, bz + 0.14], yaw: 0 };

  // 4. Held box ke saath Station B ke upar approach pose tak safe path se jao
  navigateSafely(tools, placeApproachPose, freshEnv.obstacles || []);

  // 5. Seedha neeche aakar release karo aur upar lift karo
  const lowerRes = tools.moveToPose(releasePose, { mode: 'linear', speedScale: 0.45 });
  if (!lowerRes.ok) throw new Error(`Lower to release failed: ${lowerRes.message}`);

  const openRes = tools.openGripper();
  if (!openRes.ok) throw new Error(`Open gripper failed: ${openRes.message}`);

  tools.moveToPose(placeApproachPose, { mode: 'linear', speedScale: 0.7 });

  return {
    controller: 'level-01-atlas-controller',
    scenarioId: env.scenarioId,
    seed: context.seed ?? env.seed,
    initialTcp: state.endEffectorPose.position,
    missionStatus: tools.getMissionStatus().data,
  };
}

/**
 * ±10mm sensor noise aur GRIPPER_SLIP_FAULT handle karta hai
 */
function graspWithRetry(tools, objectId, maxAttempts = 3) {
  for (let attempt = 1; attempt <= maxAttempts; attempt++) {
    const env = tools.scanEnvironment().data;
    const poseRes = tools.getObjectPose(objectId);
    if (!poseRes.ok) throw new Error(`Pose read failed: ${poseRes.message}`);

    const { position, yaw = 0 } = poseRes.data;
    const [x, y, z] = position;

    const approachPose = { position: [x, y, z + 0.12], yaw };
    const graspPose = { position: [x, y, z], yaw };

    // Approach pose tak safe obstacle-free path se jao
    navigateSafely(tools, approachPose, env.obstacles || []);

    // Seedha neeche box ke center par jao (bina kisi extra XY bias ke)
    const downRes = tools.moveToPose(graspPose, { mode: 'linear', speedScale: 0.45 });
    if (!downRes.ok) throw new Error(`Grasp descent failed: ${downRes.message}`);

    // Gripper close karo aur inspectGripper se verify karo
    const closeRes = tools.closeGripper();
    const inspectRes = tools.inspectGripper();
    const gData = inspectRes.data || {};

    const isHolding =
      closeRes.ok &&
      closeRes.code !== 'GRIPPER_SLIP_FAULT' &&
      gData.open !== true &&
      gData.isOpen !== true;

    if (isHolding) {
      // Safal grasp: seedha upar lift karo
      const liftRes = tools.moveToPose(approachPose, { mode: 'linear', speedScale: 0.65 });
      if (!liftRes.ok) throw new Error(`Lift failed: ${liftRes.message}`);
      return;
    }

    // Slip fault (GRIPPER_SLIP_FAULT) hone par gripper open karke reset karo
    tools.openGripper();
    tools.moveToPose(approachPose, { mode: 'linear', speedScale: 0.65 });
  }

  throw new Error(`Failed to grasp ${objectId} after ${maxAttempts} attempts.`);
}

/**
 * solveIK() + checkCollision() ka use karke collision-free route select aur execute karta hai
 */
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
    // 1. Direct path (checkCollision rejects if colliding === true)
    [targetPose],

    // 2. Lift-then-move at safe cruise height
    [
      { position: [startPos[0], startPos[1], highSafeZ], yaw },
      { position: [endPos[0], endPos[1], highSafeZ], yaw },
      targetPose,
    ],

    // 3. High Over-Wall trajectories (keeps forearm above 0.42m barrier)
    ...[0.72, 0.78, 0.84, 0.66].map((zHigh) => [
      { position: [startPos[0], startPos[1], zHigh], yaw },
      { position: [midX, midY, zHigh], yaw },
      { position: [endPos[0], endPos[1], zHigh], yaw },
      targetPose,
    ]),

    // 4. Outer-X detours (goes around front edge of barriers / inner blocks)
    ...[0.58, 0.64, 0.70, 0.52].flatMap((outerX) => [
      [
        { position: [startPos[0], startPos[1], highSafeZ], yaw },
        { position: [outerX, startPos[1], highSafeZ], yaw },
        { position: [outerX, endPos[1], highSafeZ], yaw },
        { position: [endPos[0], endPos[1], highSafeZ], yaw },
        targetPose,
      ],
      [
        { position: [startPos[0], startPos[1], 0.48], yaw },
        { position: [outerX, startPos[1], 0.48], yaw },
        { position: [outerX, endPos[1], 0.48], yaw },
        { position: [endPos[0], endPos[1], 0.48], yaw },
        targetPose,
      ],
    ]),
  ];

  // 5. Dynamic obstacle-specific left (+Y) and right (-Y) bypasses
  for (const obs of obsList) {
    for (const margin of [0.18, 0.24, 0.30]) {
      const leftY = obs.y + obs.hy + margin;
      const rightY = obs.y - obs.hy - margin;
      const passX = Math.max(obs.x, 0.44);

      candidateRoutes.push(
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

  // 6. Inner-X (near base) and wide Y-corridor 2-point detours (great for tall outer pillars)
  for (const detourX of [0.22, 0.26, 0.30, 0.34, 0.62, 0.68]) {
    candidateRoutes.push([
      { position: [startPos[0], startPos[1], highSafeZ], yaw },
      { position: [detourX, startPos[1], highSafeZ], yaw },
      { position: [detourX, endPos[1], highSafeZ], yaw },
      { position: [endPos[0], endPos[1], highSafeZ], yaw },
      targetPose,
    ]);
  }

  for (const route of candidateRoutes) {
    const jointPlan = validateRoute(tools, startJoints, route);
    if (jointPlan) {
      for (const joints of jointPlan) {
        const moveRes = tools.moveJoints(joints, { speedScale: 0.75 });
        if (!moveRes.ok) {
          throw new Error(`Move execution failed: ${moveRes.message}`);
        }
      }
      return;
    }
  }

  throw new Error('No collision-free path found to target pose.');
}

function validateRoute(tools, initialJoints, waypoints) {
  let prevJoints = initialJoints;
  const plannedJoints = [];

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

    plannedJoints.push(nextJoints);
    prevJoints = nextJoints;
  }

  return plannedJoints;
}

export default runMission;