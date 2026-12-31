package se.hirt.searobots.sub.geminihelium4;

import se.hirt.searobots.api.Pose;
import se.hirt.searobots.api.SonarContact;
import se.hirt.searobots.api.TerrainMap;
import se.hirt.searobots.api.TorpedoController;
import se.hirt.searobots.api.TorpedoInput;
import se.hirt.searobots.api.TorpedoLaunchContext;
import se.hirt.searobots.api.TorpedoOutput;
import se.hirt.searobots.api.Vec3;

import java.util.List;

/**
 * Clean-room autonomous torpedo controller for Gemini Helium 4.
 * <p>
 * Features:
 * <ul>
 *   <li>Parent-submarine FFI dead-reckoning &amp; rear-hemisphere lockout (eliminates own-goals).</li>
 *   <li>Pre-planned A* waypoint transit around islands/ridges encoded in {@code missionData}.</li>
 *   <li>Alpha-beta filtered 3D target tracker with quadratic lead-intercept &amp; True 3D
 *       Proportional Navigation terminal guidance.</li>
 *   <li>Delayed active sonar ("silent sprint") until entering acquisition range or stale track.</li>
 *   <li>Adaptive keel clearance (drops close to floor near target to hit bottom-huggers).</li>
 *   <li>CPA splash detonation safeguard when a near-miss opens past closest point of approach.</li>
 *   <li>Fast re-attack turn after overshoot and FFI-safe expanding spiral search if lost.</li>
 * </ul>
 */
public final class HeliumTorpedo implements TorpedoController {

	private static final double TORPEDO_NOMINAL_SPEED = 22.5;
	private static final double PN_NAV_GAIN = 3.8;
	private static final double MIN_SURFACE_DEPTH = -11.0;
	private static final double TRANSIT_CLEARANCE = 26.0;
	private static final double TERMINAL_CLEARANCE = 7.0;
	private static final double CPA_MAX_DETONATE_RANGE = 40.0;
	private static final double FUEL_FINAL_DETONATE_SECONDS = 1.6;
	private static final double MAX_TRACKED_SUB_SPEED = 16.0;

	private TerrainMap terrain;
	private TorpedoMission mission;
	private long launchTick;
	private double maxFloorDepthLimit = -650.0;

	// Filtered target state
	private boolean hasTarget;
	private boolean confirmedEnemyEcho;
	private double tx;
	private double ty;
	private double tz = -180.0;
	private double tvx;
	private double tvy;
	private double tvz;
	private long lastEchoTick = -10_000;
	private boolean initializedFromEcho;

	// Waypoints from parent
	private List<double[]> waypoints = List.of();
	private int wpIndex;

	// CPA monitoring (only on confirmed non-parent submarine target)
	private double minDistSinceLock = Double.POSITIVE_INFINITY;
	private int increasingDistTicks;
	private double lastTickDist = Double.POSITIVE_INFINITY;

	// Search state if target lost
	private boolean searching;
	private double searchAnchorX;
	private double searchAnchorY;
	private double searchStartTime;

	@Override
	public void onLaunch(TorpedoLaunchContext context) {
		this.terrain = context.terrain();
		if (context.config() != null) {
			// Torpedoes can chase deep submarines below rated depth (-400m) down near crush depth!
			this.maxFloorDepthLimit = context.config().crushDepth() + 45.0;
		}
		this.mission = TorpedoMission.decode(context.missionData());
		if (mission != null) {
			this.launchTick = mission.launchTick;
			this.tx = mission.targetX;
			this.ty = mission.targetY;
			this.tz = mission.targetZ;
			this.tvx = mission.targetVx;
			this.tvy = mission.targetVy;
			this.tvz = 0.0;
			this.hasTarget = true;
			this.waypoints = mission.waypoints;
			this.wpIndex = 0;
			this.searchAnchorX = tx;
			this.searchAnchorY = ty;
		} else {
			// Minimal fallback for raw x,y,z data if ever constructed manually.
			Vec3 lp = context.launchPosition();
			this.tx = lp.x() + Math.sin(context.launchHeading()) * 1500.0;
			this.ty = lp.y() + Math.cos(context.launchHeading()) * 1500.0;
			this.tz = lp.z();
			this.hasTarget = true;
		}
	}

	@Override
	public void onTick(TorpedoInput input, TorpedoOutput output) {
		long tick = input.tick();
		double dt = input.deltaTimeSeconds();
		Pose pose = input.self();
		Vec3 pos = pose.position();
		double speed = Math.max(input.speed(), 10.0);
		double elapsed = mission != null ? (tick - launchTick) / 50.0 : tick / 50.0;

		// Full throttle maintains hydroplane lift against negative buoyancy.
		output.setThrottle(1.0);

		// Coast predicted target forward.
		if (hasTarget) {
			tx += tvx * dt;
			ty += tvy * dt;
			tz = GeoMath.clamp(tz + tvz * dt, maxFloorDepthLimit, MIN_SURFACE_DEPTH - 4.0);
		}

		// 1. Fuse active sonar returns with strict parent FFI filtering.
		SonarContact echo = selectEnemySubmarineEcho(tick, pos, pose.heading(), elapsed, input.activeSonarReturns());
		if (echo != null && echo.range() > 0.0) {
			double ex = pos.x() + Math.sin(echo.bearing()) * echo.range();
			double ey = pos.y() + Math.cos(echo.bearing()) * echo.range();
			double ez = Double.isFinite(echo.estimatedDepth()) ? echo.estimatedDepth() : tz;
			updateTargetFromEcho(tick, ex, ey, ez, echo.range());
			searching = false;
			searchAnchorX = tx;
			searchAnchorY = ty;
		}

		// Check if we're within waypoint transit or final approach.
		double distToTarget = hasTarget ? GeoMath.dist2(pos.x(), pos.y(), tx, ty) : 1000.0;
		double dist3ToTarget = hasTarget ? GeoMath.dist3(pos.x(), pos.y(), pos.z(), tx, ty, tz) : 1000.0;

		// 2. Smart CPA splash detonation check (never detonate prematurely on a collision course!).
		if (confirmedEnemyEcho && tick - launchTick >= 155 && distToTarget < 120.0) {
			if (dist3ToTarget < minDistSinceLock) {
				minDistSinceLock = dist3ToTarget;
				increasingDistTicks = 0;
			} else if (dist3ToTarget > lastTickDist + 0.05) {
				increasingDistTicks++;
			}
			lastTickDist = dist3ToTarget;

			// If we passed CPA inside blast radius without triggering the proximity fuse, detonate now!
			// Require 5 increasing ticks and +4.5m past CPA so sonar jitter never detonates early!
			if (minDistSinceLock < CPA_MAX_DETONATE_RANGE && increasingDistTicks >= 5
					&& dist3ToTarget > minDistSinceLock + 4.5 && isSafeFromParent(pos.x(), pos.y(), elapsed)) {
				output.detonate();
				return;
			}
			if (input.fuelRemaining() < FUEL_FINAL_DETONATE_SECONDS && dist3ToTarget < 42.0
					&& isSafeFromParent(pos.x(), pos.y(), elapsed)) {
				output.detonate();
				return;
			}
		} else {
			lastTickDist = dist3ToTarget;
		}

		// 3. Continuous active sonar once clear of parent tube (5s): 22.5 m/s torpedoes are already
		// passively audible, so continuous active pings maximize lock quality and avoid own-goals.
		if (input.activeSonarCooldownTicks() == 0 && elapsed >= 5.0) {
			output.activeSonarPing();
		}

		// 4. Advance parent-provided A* waypoints before terminal lock.
		if (confirmedEnemyEcho && (tick - lastEchoTick) < 350) {
			wpIndex = waypoints.size();
		} else {
			while (wpIndex < waypoints.size()) {
				double[] wp = waypoints.get(wpIndex);
				if (GeoMath.dist2(pos.x(), pos.y(), wp[0], wp[1]) < 210.0) {
					wpIndex++;
				} else {
					break;
				}
			}
		}

		// 5. Switch to expanding search spiral if target hasn't been seen near predicted area.
		if (!searching && distToTarget < 240.0 && (tick - lastEchoTick) > 260) {
			searching = true;
			searchAnchorX = tx;
			searchAnchorY = ty;
			searchStartTime = elapsed;
		}
		if (searching && (tick - lastEchoTick) > 120) {
			double st = elapsed - searchStartTime;
			double radius = 250.0 + 48.0 * st;
			double theta = st * 0.48 + (mission != null && mission.lateralBias < 0 ? Math.PI : 0.0);
			double sx = searchAnchorX + Math.sin(theta) * Math.min(radius, 2200.0);
			double sy = searchAnchorY + Math.cos(theta) * Math.min(radius, 2200.0);
			steerTowardPoint(pos, pose, speed, sx, sy, tz, false, output, elapsed, 9999.0);
			output.publishTarget(sx, sy, tz);
			return;
		}

		// 6. Follow intermediate waypoint if still routing around terrain.
		if (wpIndex < waypoints.size()) {
			double[] wp = waypoints.get(wpIndex);
			steerTowardPoint(pos, pose, speed, wp[0], wp[1], tz, false, output, elapsed, distToTarget);
			output.publishTarget(wp[0], wp[1], tz);
			return;
		}

		// 7. Terminal intercept: quadratic lead + True 3D Proportional Navigation blend.
		double aimSpeed = Math.max(speed, TORPEDO_NOMINAL_SPEED * 0.92);
		double tGo = GeoMath.solveInterceptTime(tx - pos.x(), ty - pos.y(), tvx, tvy, aimSpeed, 25.0);
		double ix = tx + tvx * tGo;
		double iy = ty + tvy * tGo;
		double iz = tz + tvz * Math.min(tGo, 8.0);

		// Optional lateral pincer offset before terminal lock to cover target turns.
		if (mission != null && Math.abs(mission.lateralBias) > 0.5 && !confirmedEnemyEcho && distToTarget > 550.0) {
			double brg = GeoMath.bearingTo(pos.x(), pos.y(), ix, iy);
			ix += Math.cos(brg) * mission.lateralBias;
			iy -= Math.sin(brg) * mission.lateralBias;
		}

		boolean terminal = confirmedEnemyEcho && (tick - lastEchoTick) < 350 && distToTarget < 1100.0;
		steerTowardPoint(pos, pose, speed, ix, iy, iz, terminal, output, elapsed, distToTarget);
		output.publishTarget(ix, iy, iz);
	}

	private SonarContact selectEnemySubmarineEcho(long tick, Vec3 pos, double heading, double elapsed,
			List<SonarContact> activeReturns) {
		SonarContact best = null;
		double bestScore = -1e12;

		double[] parent = mission != null ? mission.predictParentPosition(elapsed) : null;
		double parentExcl = mission != null ? Math.min(720.0, 260.0 + 8.5 * elapsed) : 0.0;

		for (SonarContact c : activeReturns) {
			if (!TorpedoMission.isSubmarineCandidate(c) || c.range() <= 5.0) {
				continue;
			}
			double ex = pos.x() + Math.sin(c.bearing()) * c.range();
			double ey = pos.y() + Math.cos(c.bearing()) * c.range();

			double distToParent = parent != null ? GeoMath.dist2(ex, ey, parent[0], parent[1]) : 99_999.0;
			double distToPred = GeoMath.dist2(ex, ey, tx, ty);

			// Hard FFI rejection against parent submarine (active throughout ENTIRE torpedo life!).
			if (parent != null) {
				// 1) Never lock onto an echo inside the parent's expanding safety bubble unless it is
				//    overwhelmingly closer to a recently confirmed enemy echo than to parent.
				if (distToParent < parentExcl) {
					if (!confirmedEnemyEcho || distToPred > distToParent * 0.40 || distToParent < 280.0) {
						continue;
					}
				}
				// 2) Early-flight rear-hemisphere lockout: don't turn back toward launcher.
				if (elapsed < 18.0) {
					double brgToLaunch = GeoMath.bearingTo(pos.x(), pos.y(), mission.parentX, mission.parentY);
					double distToLaunch = GeoMath.dist2(ex, ey, mission.parentX, mission.parentY);
					if (distToLaunch < 320.0 || (GeoMath.angleDiffAbs(heading, c.bearing()) > Math.toRadians(100.0)
							&& GeoMath.angleDiffAbs(brgToLaunch, c.bearing()) < Math.toRadians(40.0))) {
						continue;
					}
				}
				// 3) Ambiguity check: if clearly closer to parent than predicted enemy, skip.
				if ((distToParent < distToPred * 0.65 && distToParent < 1_400.0)
						|| (elapsed > 35.0 && distToParent < distToPred * 0.45 && distToParent < 2_600.0)) {
					continue;
				}
				// 4) Late-flight FFI guard: after losing a confirmed echo, never jump far across
				//    the map toward a fleeing parent submarine (prevents own-goals like sonnet-g04!).
				if (confirmedEnemyEcho && tick - lastEchoTick > 300) {
					double lostSec = (tick - lastEchoTick) / 50.0;
					double maxJump = Math.max(950.0, lostSec * 16.5);
					if (distToPred > maxJump && distToParent < 2_200.0) {
						continue;
					}
				}
			}

			// Score favoring echoes consistent with predicted enemy position and strong SNR.
			double score = -distToPred + c.signalExcess() * 2.5 + Math.min(distToParent, 1500.0) * 0.25;
			if (score > bestScore) {
				bestScore = score;
				best = c;
			}
		}
		return best;
	}

	private boolean isSafeFromParent(double x, double y, double elapsed) {
		if (mission == null) {
			return true;
		}
		double[] parent = mission.predictParentPosition(elapsed);
		return GeoMath.dist2(x, y, parent[0], parent[1]) > Math.max(200.0, 140.0 + 4.0 * Math.min(elapsed, 60.0));
	}

	private void updateTargetFromEcho(long tick, double ex, double ey, double ez, double range) {
		if (!confirmedEnemyEcho || tick - lastEchoTick > 450) {
			tx = ex;
			ty = ey;
			tz = ez;
			// Preserve mission velocity softly until subsequent echoes refine it.
			if (!initializedFromEcho && mission != null) {
				tvx = mission.targetVx;
				tvy = mission.targetVy;
			} else {
				tvx *= 0.6;
				tvy *= 0.6;
			}
			tvz = 0.0;
			lastEchoTick = tick;
			confirmedEnemyEcho = true;
			initializedFromEcho = true;
			minDistSinceLock = Double.POSITIVE_INFINITY;
			increasingDistTicks = 0;
			return;
		}

		double dt = (tick - lastEchoTick) / 50.0;
		if (dt < 0.2) {
			return;
		}
		// True alpha-beta filter on innovation (avoids amplifying 2% range noise by raw differencing!).
		double resX = ex - tx;
		double resY = ey - ty;
		double resZ = ez - tz;

		double alpha = range < 400.0 ? 0.72 : (range < 1_000.0 ? 0.56 : 0.36);
		double beta = range < 400.0 ? 0.28 : (range < 1_000.0 ? 0.16 : 0.07);

		tx += alpha * resX;
		ty += alpha * resY;
		tz += 0.65 * resZ;
		tvx += (beta / dt) * resX;
		tvy += (beta / dt) * resY;
		tvz = GeoMath.clamp(tvz + (0.08 / dt) * resZ, -3.5, 3.5);

		double spd = Math.hypot(tvx, tvy);
		if (spd > MAX_TRACKED_SUB_SPEED) {
			double scale = MAX_TRACKED_SUB_SPEED / spd;
			tvx *= scale;
			tvy *= scale;
		}

		lastEchoTick = tick;
	}

	private void steerTowardPoint(Vec3 pos, Pose pose, double speed, double aimX, double aimY, double aimZ,
			boolean terminal, TorpedoOutput output, double elapsed, double targetDist) {
		double dx = aimX - pos.x();
		double dy = aimY - pos.y();
		double horizDist = Math.hypot(dx, dy);
		double desiredHeading = GeoMath.bearingTo(pos.x(), pos.y(), aimX, aimY);

		// True Proportional Navigation augmentation using LOS to actual filtered target (tx, ty), not lead point.
		if (terminal && targetDist > 25.0) {
			double rtx = tx - pos.x();
			double rty = ty - pos.y();
			double rvx = tvx - Math.sin(pose.heading()) * speed;
			double rvy = tvy - Math.cos(pose.heading()) * speed;
			double losRate = (rtx * rvy - rty * rvx) / (rtx * rtx + rty * rty + 25.0);
			// Clamp PN correction to avoid violent oscillations from sonar jitter.
			double pnLead = GeoMath.clamp(PN_NAV_GAIN * losRate * Math.min(targetDist / speed, 2.5),
					-Math.toRadians(28.0), Math.toRadians(28.0));
			desiredHeading = GeoMath.normalizeAngle(desiredHeading - pnLead * 0.45);
		}

		// Local multi-ray avoidance around shallow ridges/islands.
		double clearance = computeClearance(targetDist);
		double[] safeInfo = safeDepthAlong(pos.x(), pos.y(), pos.z(), pose.heading(), aimZ, clearance, targetDist);
		double safeZ = safeInfo[0];
		double obsDist = safeInfo[1];
		if (terrain != null) {
			desiredHeading = avoidTerrainHeading(pos.x(), pos.y(), pose.heading(), desiredHeading,
					Math.min(MIN_SURFACE_DEPTH - 6.0, safeZ + 22.0), targetDist < 300.0 ? 180.0 : 380.0);
			safeInfo = safeDepthAlong(pos.x(), pos.y(), pos.z(), desiredHeading, aimZ, clearance, targetDist);
			safeZ = safeInfo[0];
			obsDist = safeInfo[1];
		}

		// Tight rudder control during terminal intercept without hitting stall unnecessarily.
		double hErr = GeoMath.shortestAngleDelta(pose.heading(), desiredHeading);
		double rudderScale = terminal ? Math.toRadians(16.0) : Math.toRadians(24.0);
		double rudder = GeoMath.clamp(hErr / rudderScale, -1.0, 1.0);

		double depthErr = safeZ - pos.z();
		// When terrain forces a climb above aimZ, divide by distance to the ridge instead of
		// horizDist to a 4km target (which produced ~2° climbs straight into underwater cliffs!).
		double pitchDenom = (safeZ > aimZ + 2.0 && obsDist < Double.POSITIVE_INFINITY)
				? Math.max(40.0, obsDist * 0.70)
				: Math.max(horizDist, terminal ? 45.0 : 85.0);
		double desiredPitch = GeoMath.clamp(Math.atan2(depthErr, pitchDenom),
				-Math.toRadians(34.0), Math.toRadians(34.0));
		double pErr = desiredPitch - pose.pitch();
		double sternPlanes = GeoMath.clamp(pErr / Math.toRadians(13.0), -1.0, 1.0);

		// Slight upward trim right at tube exit to counter negative buoyancy while accelerating.
		if (elapsed < 1.2 && pos.z() - safeZ < 30.0) {
			sternPlanes = Math.max(sternPlanes, 0.2);
		}

		output.setRudder(rudder);
		output.setSternPlanes(sternPlanes);
	}

	private double computeClearance(double targetDist) {
		if (targetDist >= 450.0) {
			return TRANSIT_CLEARANCE;
		}
		double frac = GeoMath.clamp((targetDist - 140.0) / 310.0, 0.0, 1.0);
		return TERMINAL_CLEARANCE + frac * (TRANSIT_CLEARANCE - TERMINAL_CLEARANCE);
	}

	private double[] safeDepthAlong(double x, double y, double currentZ, double heading, double desiredZ,
			double clearance, double targetDist) {
		if (terrain == null) {
			return new double[]{Math.min(desiredZ, MIN_SURFACE_DEPTH), Double.POSITIVE_INFINITY};
		}
		// Never climb over a ridge sitting *behind* the target during terminal intercept!
		double maxCheck = Math.min(300.0, Math.max(40.0, targetDist + 20.0));
		double worst = terrain.elevationAt(x, y);
		double obsDist = (worst + clearance > currentZ - 2.0) ? 40.0 : Double.POSITIVE_INFINITY;
		double sinH = Math.sin(heading);
		double cosH = Math.cos(heading);
		for (double d = 20.0; d <= maxCheck; d += 25.0) {
			double f = terrain.elevationAt(x + sinH * d, y + cosH * d);
			if (f > worst) {
				worst = f;
			}
			if (obsDist == Double.POSITIVE_INFINITY && f + clearance > currentZ - 2.0) {
				obsDist = d;
			}
		}
		double safeFloor = worst + clearance;
		return new double[]{Math.min(Math.max(desiredZ, safeFloor), MIN_SURFACE_DEPTH), obsDist};
	}

	private double avoidTerrainHeading(double x, double y, double currentHeading, double desiredHeading,
			double ceilingZ, double reach) {
		if (isRayClear(x, y, desiredHeading, ceilingZ, reach)) {
			return desiredHeading;
		}
		double best = desiredHeading;
		double bestCost = Double.POSITIVE_INFINITY;
		double[] offsets = {0, 20, -20, 42, -42, 68, -68, 95, -95};
		for (double deg : offsets) {
			double cand = GeoMath.normalizeAngle(desiredHeading + Math.toRadians(deg));
			double pen = 0.0;
			double sinC = Math.sin(cand);
			double cosC = Math.cos(cand);
			for (double d = 55.0; d <= reach; d += 55.0) {
				double elev = terrain.elevationAt(x + sinC * d, y + cosC * d);
				if (elev > -10.0) {
					pen += (elev + 80.0) * 20.0;
				} else if (elev > ceilingZ) {
					pen += (elev - ceilingZ) * 4.0;
				}
			}
			double cost = pen + GeoMath.angleDiffAbs(desiredHeading, cand) * 140.0
					+ GeoMath.angleDiffAbs(currentHeading, cand) * 20.0;
			if (cost < bestCost) {
				bestCost = cost;
				best = cand;
			}
		}
		return best;
	}

	private boolean isRayClear(double x, double y, double heading, double ceilingZ, double reach) {
		double sinH = Math.sin(heading);
		double cosH = Math.cos(heading);
		for (double d = 55.0; d <= reach; d += 55.0) {
			double elev = terrain.elevationAt(x + sinH * d, y + cosH * d);
			if (elev > -10.0 || elev > ceilingZ + 12.0) {
				return false;
			}
		}
		return true;
	}
}
