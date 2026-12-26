package se.hirt.searobots.sub.geminihelium4;

import se.hirt.searobots.api.BattleArea;
import se.hirt.searobots.api.PathPlanner;
import se.hirt.searobots.api.TerrainMap;
import se.hirt.searobots.api.ThermalLayer;
import se.hirt.searobots.api.Vec3;

import java.util.ArrayList;
import java.util.List;

/**
 * Clean-room acoustic propagation, thermocline exploitation, terrain occlusion, and
 * all-mode collision-proof obstacle avoidance helper.
 */
final class AcousticNav {

	private static final double MIN_SURFACE_DEPTH = -56.0;
	private static final double BASE_CAVITATION_SPEED = 5.0;
	private static final double CAVITATION_DEPTH_FACTOR = 0.02;

	private final TerrainMap terrain;
	private final BattleArea battleArea;
	private final List<ThermalLayer> thermalLayers;
	private final double ratedDepth;
	private final PathPlanner deepSubPlanner;
	private final PathPlanner fallbackSubPlanner;
	private final PathPlanner shallowSubPlanner;
	private final PathPlanner torpedoPlanner;

	AcousticNav(TerrainMap terrain, BattleArea battleArea, List<ThermalLayer> thermalLayers, double ratedDepth) {
		this.terrain = terrain;
		this.battleArea = battleArea;
		this.thermalLayers = thermalLayers != null ? List.copyOf(thermalLayers) : List.of();
		this.ratedDepth = ratedDepth;
		this.deepSubPlanner = new PathPlanner(terrain, -115.0, 270.0, 120.0);
		this.fallbackSubPlanner = new PathPlanner(terrain, -78.0, 200.0, 120.0);
		this.shallowSubPlanner = new PathPlanner(terrain, -50.0, 140.0, 120.0);
		this.torpedoPlanner = new PathPlanner(terrain, -36.0, 80.0, 120.0);
	}

	double cavitationSpeedAt(double depthZ) {
		return BASE_CAVITATION_SPEED + Math.max(0.0, -depthZ) * CAVITATION_DEPTH_FACTOR;
	}

	double maxSafeDepth(int hp, int startingHp) {
		double frac = startingHp > 0 ? GeoMath.clamp((double) hp / startingHp, 0.0, 1.0) : 1.0;
		double damageWeakening = 0.35 * (1.0 - frac);
		double effectiveRated = ratedDepth * (1.0 - damageWeakening);
		return Math.min(MIN_SURFACE_DEPTH - 20.0, effectiveRated + 40.0);
	}

	double clampOperatingDepth(double desiredZ, int hp, int startingHp) {
		return GeoMath.clamp(desiredZ, maxSafeDepth(hp, startingHp), MIN_SURFACE_DEPTH);
	}

	double thermoclineLossDb(double z1, double z2) {
		double total = 0.0;
		for (ThermalLayer layer : thermalLayers) {
			double top = layer.top();
			double bottom = layer.bottom();
			boolean above1 = z1 > top;
			boolean below1 = z1 < bottom;
			boolean above2 = z2 > top;
			boolean below2 = z2 < bottom;
			if ((above1 && above2) || (below1 && below2)) {
				total -= 2.0;
				continue;
			}
			double strength = GeoMath.clamp(3.0 + 0.5 * layer.gradient(), 5.0, 12.0);
			if (above1 != above2 && below1 != below2) {
				total += strength;
			} else if (layer.thickness() < 1.0) {
				total += strength;
			} else {
				double c1 = GeoMath.clamp(z1, bottom, top);
				double c2 = GeoMath.clamp(z2, bottom, top);
				total += strength * Math.abs(c1 - c2) / layer.thickness();
			}
		}
		return total;
	}

	double pickStealthDepth(double x, double y, double enemyDepthZ, double floorClearance, int hp, int startingHp) {
		double floor = localWorstFloor(x, y, 400.0);
		double shallowBound = MIN_SURFACE_DEPTH;
		double deepBound = Math.max(maxSafeDepth(hp, startingHp), floor + floorClearance + 18.0);
		if (deepBound >= shallowBound) {
			return GeoMath.clamp(floor + floorClearance, maxSafeDepth(hp, startingHp), -38.0);
		}
		if (thermalLayers.isEmpty()) {
			return deepBound + 0.22 * (shallowBound - deepBound);
		}
		double bestZ = deepBound + 12.0;
		double bestScore = -1e9;
		for (double z = deepBound; z <= shallowBound; z += 18.0) {
			double loss = thermoclineLossDb(z, enemyDepthZ);
			double score = loss + 0.014 * (-z);
			if (score > bestScore) {
				bestScore = score;
				bestZ = z;
			}
		}
		return bestZ;
	}

	double pickListeningDepth(double x, double y, double targetDepthZ, double floorClearance, int hp, int startingHp) {
		double floor = localWorstFloor(x, y, 400.0);
		double shallowBound = MIN_SURFACE_DEPTH;
		double deepBound = Math.max(maxSafeDepth(hp, startingHp), floor + floorClearance + 18.0);
		if (deepBound >= shallowBound) {
			return GeoMath.clamp(floor + floorClearance, maxSafeDepth(hp, startingHp), -38.0);
		}
		double bestZ = GeoMath.clamp(targetDepthZ, deepBound, shallowBound);
		double bestScore = -1e9;
		for (double z = deepBound; z <= shallowBound; z += 20.0) {
			double loss = thermoclineLossDb(z, targetDepthZ);
			double score = -loss + 0.012 * (-z);
			if (score > bestScore) {
				bestScore = score;
				bestZ = z;
			}
		}
		return bestZ;
	}

	double estimateTerrainOcclusionDb(double x1, double y1, double z1, double x2, double y2, double z2, double stepMeters) {
		double dx = x2 - x1;
		double dy = y2 - y1;
		double dist = Math.hypot(dx, dy);
		if (dist < 20.0) {
			return 0.0;
		}
		int steps = Math.max(2, (int) Math.ceil(dist / stepMeters));
		double scale = stepMeters / Math.max(1.0, terrain.getCellSize() * 0.5);
		double occ = 0.0;
		for (int i = 1; i < steps; i++) {
			double t = (double) i / steps;
			double fx = x1 + dx * t;
			double fy = y1 + dy * t;
			double rayZ = z1 + (z2 - z1) * t;
			double elev = terrain.elevationAt(fx, fy);
			if (elev > rayZ) {
				if (elev >= 0.0) {
					occ += 15.0 * scale;
				} else {
					double excess = elev - rayZ;
					occ += 7.5 * scale * Math.min(1.0, excess / 50.0);
				}
			}
		}
		return occ;
	}

	double floorAt(double x, double y) {
		return terrain.elevationAt(x, y);
	}

	double localWorstFloor(double x, double y, double radius) {
		double worst = terrain.elevationAt(x, y);
		for (int i = 0; i < 8; i++) {
			double a = i * (Math.PI / 4.0);
			double f = terrain.elevationAt(x + Math.sin(a) * radius, y + Math.cos(a) * radius);
			if (f > worst) {
				worst = f;
			}
			double fMid = terrain.elevationAt(x + Math.sin(a) * radius * 0.5, y + Math.cos(a) * radius * 0.5);
			if (fMid > worst) {
				worst = fMid;
			}
		}
		return worst;
	}

	List<Vec3> planSubRoute(double sx, double sy, double gx, double gy, double cruiseDepth) {
		List<Vec3> path = deepSubPlanner.findPath(sx, sy, gx, gy, cruiseDepth, 0.35, 320.0);
		if (!path.isEmpty()) {
			return path;
		}
		path = fallbackSubPlanner.findPath(sx, sy, gx, gy, Math.max(cruiseDepth, -90.0), 0.35, 280.0);
		if (!path.isEmpty()) {
			return path;
		}
		path = shallowSubPlanner.findPath(sx, sy, gx, gy, Math.max(cruiseDepth, -56.0), 0.35, 240.0);
		if (!path.isEmpty()) {
			return path;
		}
		return List.of(new Vec3(gx, gy, cruiseDepth));
	}

	List<Vec3> planTorpedoWaypoints(double sx, double sy, double gx, double gy, double cruiseZ, int maxWaypoints) {
		double clearZ = Math.min(-25.0, cruiseZ);
		if (estimateTerrainOcclusionDb(sx, sy, clearZ, gx, gy, clearZ, 50.0) < 25.0
				&& isSegmentClear(sx, sy, gx, gy, -32.0, 60.0)) {
			return List.of();
		}
		List<Vec3> raw = torpedoPlanner.findPath(sx, sy, gx, gy, cruiseZ, 0.4, 240.0);
		if (raw.size() <= 1) {
			return List.of();
		}
		List<Vec3> intermediates = new ArrayList<>();
		int usable = raw.size() - 1;
		if (usable <= maxWaypoints) {
			for (int i = 0; i < usable; i++) {
				intermediates.add(raw.get(i));
			}
		} else {
			for (int i = 0; i < maxWaypoints; i++) {
				int idx = (int) Math.round((i + 1.0) * usable / (maxWaypoints + 1.0)) - 1;
				idx = Math.clamp(idx, 0, usable - 1);
				if (intermediates.isEmpty()
						|| GeoMath.dist2(intermediates.getLast().x(), intermediates.getLast().y(),
								raw.get(idx).x(), raw.get(idx).y()) > 120.0) {
					intermediates.add(raw.get(idx));
				}
			}
		}
		return intermediates;
	}

	boolean isSegmentClear(double x1, double y1, double x2, double y2, double minWaterDepth, double stepMeters) {
		double dist = GeoMath.dist2(x1, y1, x2, y2);
		int steps = Math.max(2, (int) Math.ceil(dist / stepMeters));
		for (int i = 1; i <= steps; i++) {
			double t = (double) i / steps;
			double fx = x1 + (x2 - x1) * t;
			double fy = y1 + (y2 - y1) * t;
			if (terrain.elevationAt(fx, fy) > minWaterDepth) {
				return false;
			}
		}
		return true;
	}

	/**
	 * Checks steep terrain immediately ahead along the submarine's ACTUAL heading so the hull
	 * slows down and climbs before a 37.5m bow impacts a steep underwater cliff wall.
	 * Uses a climbable-slope envelope ({@code currentZ + 0.14*d - clearanceMargin}) so gentle
	 * undulating seafloors ahead never trigger false emergency braking during EVADE sprints.
	 */
	double cliffDistanceAhead(double x, double y, double currentZ, double actualHeading, double pitchRad,
			double clearanceMargin, double maxReach) {
		double sinH = Math.sin(actualHeading);
		double cosH = Math.cos(actualHeading);
		double perpX = cosH * 32.0;
		double perpY = -sinH * 32.0;
		double diveSlope = pitchRad < -0.02 ? Math.tan(pitchRad) : 0.0;
		for (double d = 20.0; d <= maxReach; d += 25.0) {
			double px = x + sinH * d;
			double py = y + cosH * d;
			double fc = terrain.elevationAt(px, py);
			double fl = terrain.elevationAt(px - perpX, py - perpY);
			double fr = terrain.elevationAt(px + perpX, py + perpY);
			double worst = Math.max(fc, Math.max(fl, fr));
			double projectedZ = diveSlope < 0.0
					? currentZ + diveSlope * Math.min(d, 180.0)
					: Math.min(-42.0, currentZ + 0.14 * d);
			double margin = diveSlope < 0.0 ? Math.max(clearanceMargin, 34.0) : clearanceMargin;
			if (worst > projectedZ - margin || worst > -28.0) {
				return d;
			}
		}
		return Double.POSITIVE_INFINITY;
	}

	/**
	 * Scores how fast and deep a straight escape ray is for tail-running at 15 m/s without braking,
	 * hitting shoals, or crowding the arena boundary. Higher is better.
	 */
	double scoreEscapeRay(double x, double y, double currentZ, double heading, double reach) {
		double sinH = Math.sin(heading);
		double cosH = Math.cos(heading);
		double perpX = cosH * 42.0;
		double perpY = -sinH * 42.0;
		double penalty = 0.0;
		double d = 40.0;
		while (d <= reach) {
			double px = x + sinH * d;
			double py = y + cosH * d;
			double worst = Math.max(terrain.elevationAt(px, py),
					Math.max(terrain.elevationAt(px - perpX, py - perpY),
							terrain.elevationAt(px + perpX, py + perpY)));
			double reachableZ = Math.min(-52.0, currentZ + 0.14 * d);
			double weight = Math.max(0.4, 2.0 - 1.2 * (d / reach));
			if (worst > -40.0) {
				penalty += 2_500.0 * weight;
			} else if (worst > reachableZ - 38.0) {
				penalty += (worst - (reachableZ - 38.0) + 25.0) * 18.0 * weight;
			} else if (worst > -145.0) {
				penalty += (worst + 145.0) * 2.5 * weight;
			}
			double bDist = battleArea.distanceToBoundary(px, py);
			if (bDist < 1_000.0) {
				penalty += (1_000.0 - bDist) * (bDist < 450.0 ? 8.0 : 1.5);
			}
			d += d < 350.0 ? 70.0 : 140.0;
		}
		return -penalty;
	}

	/**
	 * Adjusts desired heading smoothly around underwater walls, steep ridges, and battle-area
	 * boundaries in ALL modes, stepping finely from 20 m so steep seamounts are never missed.
	 * When {@code avoidThreatBearing} is finite (during EVADE), turning back toward the incoming
	 * torpedo is penalized so terrain detours never reverse straight into a torpedo.
	 */
	double steerSafeHeading(double x, double y, double currentZ, double currentHeading, double pitchRad,
			double desiredHeading, double currentSpeed, double boundaryMargin, double shallowCeiling,
			boolean strictEngageMode, double avoidThreatBearing) {
		double lookahead = 520.0 + currentSpeed * 38.0;
		double bDistNow = battleArea.distanceToBoundary(x, y);
		if (bDistNow < 760.0) {
			// Hard emergency return inside battle area (never forfeit by leaving boundary!).
			desiredHeading = GeoMath.bearingTo(x, y, 0.0, 0.0);
		}
		double targetHdg = applyBoundaryTurn(x, y, desiredHeading, boundaryMargin);

		double effectiveCeiling = strictEngageMode ? Math.min(-36.0, currentZ - 14.0) : shallowCeiling;
		double currentClear = rayClearanceScore(x, y, currentZ, pitchRad, targetHdg, lookahead, effectiveCeiling);
		double boundaryAhead = battleArea.distanceToBoundary(x + Math.sin(targetHdg) * 420.0,
				y + Math.cos(targetHdg) * 420.0);
		if (currentClear <= 0.0 && boundaryAhead > 340.0) {
			return targetHdg;
		}

		double bestHdg = targetHdg;
		double bestCost = Double.POSITIVE_INFINITY;
		double[] offsetsDeg = {0, 15, -15, 30, -30, 48, -48, 68, -68, 90, -90, 115, -115, 145, -145, 180};
		for (double offDeg : offsetsDeg) {
			double cand = GeoMath.normalizeAngle(targetHdg + Math.toRadians(offDeg));
			double sinC = Math.sin(cand);
			double cosC = Math.cos(cand);
			double bNear = battleArea.distanceToBoundary(x + sinC * 360.0, y + cosC * 360.0);
			double bFar = battleArea.distanceToBoundary(x + sinC * 760.0, y + cosC * 760.0);
			double wallPenalty = 0.0;
			if (bNear < 320.0) {
				// Strictly dominates terrain penalty so we NEVER exit the battle area!
				wallPenalty += 1_000_000.0 + (320.0 - bNear) * 2_000.0;
			}
			if (bFar < 380.0) {
				wallPenalty += (380.0 - bFar) * 90.0;
			}
			double terrainPenalty = rayClearanceScore(x, y, currentZ, pitchRad, cand, lookahead, effectiveCeiling);
			double torpedoPenalty = 0.0;
			if (Double.isFinite(avoidThreatBearing) && bDistNow >= 760.0) {
				double threatSep = GeoMath.angleDiffAbs(cand, avoidThreatBearing);
				if (threatSep < Math.toRadians(95.0)) {
					double frac = (Math.toRadians(95.0) - threatSep) / Math.toRadians(95.0);
					torpedoPenalty = 25_000.0 * frac * frac;
				}
			}
			double turnPenalty = GeoMath.angleDiffAbs(targetHdg, cand) * 165.0
					+ GeoMath.angleDiffAbs(currentHeading, cand) * 55.0;
			double cost = terrainPenalty + wallPenalty + torpedoPenalty + turnPenalty;
			if (cost < bestCost) {
				bestCost = cost;
				bestHdg = cand;
			}
		}
		return bestHdg;
	}

	private double rayClearanceScore(double x, double y, double currentZ, double pitchRad, double heading,
			double lookahead, double shallowCeiling) {
		double sinH = Math.sin(heading);
		double cosH = Math.cos(heading);
		double perpX = cosH * 44.0;
		double perpY = -sinH * 44.0;
		double penalty = 0.0;
		double diveDrop = pitchRad < -0.04 ? Math.tan(pitchRad) : 0.0;
		double cliffCeiling = Math.min(-38.0, currentZ - 32.0);

		double d = 20.0;
		while (d <= lookahead) {
			double px = x + sinH * d;
			double py = y + cosH * d;
			double fc = terrain.elevationAt(px, py);
			double fl = terrain.elevationAt(px - perpX, py - perpY);
			double fr = terrain.elevationAt(px + perpX, py + perpY);
			double worst = Math.max(fc, Math.max(fl, fr));

			double projectedZ = diveDrop < 0.0
					? currentZ + diveDrop * Math.min(d, 160.0)
					: currentZ + 0.16 * d;
			double slopeCeiling = Math.min(cliffCeiling, projectedZ - 34.0);
			double weight = Math.max(0.45, 2.4 - 1.7 * (d / lookahead));
			if (worst > slopeCeiling) {
				penalty += (worst - slopeCeiling + 70.0) * 44.0 * weight;
			} else if (worst > shallowCeiling && d < 320.0) {
				penalty += (worst - shallowCeiling + 20.0) * 6.0 * weight;
			}
			if (worst > -52.0) {
				penalty += 22_000.0 * weight;
			}
			d += d < 220.0 ? 25.0 : 50.0;
		}
		return penalty;
	}

	private double applyBoundaryTurn(double x, double y, double desiredHeading, double margin) {
		double dist = battleArea.distanceToBoundary(x, y);
		if (dist >= margin) {
			return desiredHeading;
		}
		double toCenter = GeoMath.bearingTo(x, y, 0.0, 0.0);
		if (dist < margin * 0.45) {
			return toCenter;
		}
		double blend = GeoMath.clamp((margin - dist) / (margin * 0.55), 0.0, 1.0);
		double delta = GeoMath.shortestAngleDelta(desiredHeading, toCenter);
		return GeoMath.normalizeAngle(desiredHeading + delta * blend);
	}

	/**
	 * Checks terrain floor along BOTH the submarine's actual heading (drift path!) AND desired
	 * heading starting from 0 m, so climbs begin early enough for a 75 m hull to clear cliffs.
	 */
	double safeTargetDepthAhead(double x, double y, double actualHeading, double desiredHeading, double speed,
			double desiredDepth, double clearance, int hp, int startingHp) {
		double worstFloor = localWorstFloor(x, y, 64.0);
		double reach = 420.0 + Math.max(0.0, speed) * 38.0;

		double sinA = Math.sin(actualHeading);
		double cosA = Math.cos(actualHeading);
		double perpAX = cosA * 44.0;
		double perpAY = -sinA * 44.0;
		double d = 18.0;
		while (d <= reach) {
			double px = x + sinA * d;
			double py = y + cosA * d;
			double f = Math.max(terrain.elevationAt(px, py),
					Math.max(terrain.elevationAt(px - perpAX, py - perpAY),
							terrain.elevationAt(px + perpAX, py + perpAY)));
			if (f > worstFloor) {
				worstFloor = f;
			}
			d += d < 180.0 ? 30.0 : 55.0;
		}
		// Slight ±14° shoulders along current yaw inertia.
		for (double side : new double[]{-0.24, 0.24}) {
			double sh = actualHeading + side;
			double sinS = Math.sin(sh);
			double cosS = Math.cos(sh);
			for (double sd = 70.0; sd <= 240.0; sd += 85.0) {
				double f = terrain.elevationAt(x + sinS * sd, y + cosS * sd);
				if (f > worstFloor) {
					worstFloor = f;
				}
			}
		}

		double sinD = Math.sin(desiredHeading);
		double cosD = Math.cos(desiredHeading);
		for (double dd = 40.0; dd <= reach * 0.85; dd += 45.0) {
			double f = terrain.elevationAt(x + sinD * dd, y + cosD * dd);
			if (f > worstFloor) {
				worstFloor = f;
			}
		}

		double floorLimit = worstFloor + clearance;
		if (floorLimit > -42.0) {
			// Cap safely below surface to prevent broaching to z=0 or grounding on beaches.
			return Math.min(-38.0, Math.max(floorLimit, worstFloor + 20.0));
		}
		return clampOperatingDepth(Math.max(desiredDepth, floorLimit), hp, startingHp);
	}

	double boundaryDistance(double x, double y) {
		return battleArea.distanceToBoundary(x, y);
	}

	double areaExtent() {
		return battleArea.extent();
	}
}
