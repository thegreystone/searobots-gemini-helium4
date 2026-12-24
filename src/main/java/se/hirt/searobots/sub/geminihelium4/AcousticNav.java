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
 * all-mode obstacle avoidance helper.
 */
final class AcousticNav {

	private static final double MIN_SURFACE_DEPTH = -56.0;
	private static final double BASE_CAVITATION_SPEED = 5.0;
	private static final double CAVITATION_DEPTH_FACTOR = 0.02;

	private final TerrainMap terrain;
	private final BattleArea battleArea;
	private final List<ThermalLayer> thermalLayers;
	private final double ratedDepth;
	private final PathPlanner subPlanner;
	private final PathPlanner torpedoPlanner;

	AcousticNav(TerrainMap terrain, BattleArea battleArea, List<ThermalLayer> thermalLayers, double ratedDepth) {
		this.terrain = terrain;
		this.battleArea = battleArea;
		this.thermalLayers = thermalLayers != null ? List.copyOf(thermalLayers) : List.of();
		this.ratedDepth = ratedDepth;
		this.subPlanner = new PathPlanner(terrain, -80.0, 230.0, 120.0);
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

	/**
	 * Finds a safe stealth depth that maximizes thermocline shielding against {@code enemyDepthZ}
	 * while staying deep enough for good cavitation margin and clear of the sea floor.
	 */
	double pickStealthDepth(double x, double y, double enemyDepthZ, double floorClearance, int hp, int startingHp) {
		double floor = localWorstFloor(x, y, 180.0);
		double shallowBound = MIN_SURFACE_DEPTH;
		double deepBound = Math.max(maxSafeDepth(hp, startingHp), floor + floorClearance);
		if (deepBound >= shallowBound) {
			return GeoMath.clamp(floor + floorClearance, maxSafeDepth(hp, startingHp), -35.0);
		}
		if (thermalLayers.isEmpty()) {
			return deepBound + 0.15 * (shallowBound - deepBound);
		}
		double bestZ = deepBound + 10.0;
		double bestScore = -1e9;
		for (double z = deepBound; z <= shallowBound; z += 18.0) {
			double loss = thermoclineLossDb(z, enemyDepthZ);
			// Mildly prefer deeper water for higher cavitation speed margin.
			double score = loss + 0.015 * (-z);
			if (score > bestScore) {
				bestScore = score;
				bestZ = z;
			}
		}
		return bestZ;
	}

	/**
	 * Finds a listening depth on the same side of the strongest thermocline as {@code targetDepthZ}
	 * to exploit sound ducting (-2 dB per layer), while respecting terrain and safety depth.
	 */
	double pickListeningDepth(double x, double y, double targetDepthZ, double floorClearance, int hp, int startingHp) {
		double floor = localWorstFloor(x, y, 180.0);
		double shallowBound = MIN_SURFACE_DEPTH;
		double deepBound = Math.max(maxSafeDepth(hp, startingHp), floor + floorClearance);
		if (deepBound >= shallowBound) {
			return GeoMath.clamp(floor + floorClearance, maxSafeDepth(hp, startingHp), -35.0);
		}
		double bestZ = GeoMath.clamp(targetDepthZ, deepBound, shallowBound);
		double bestScore = -1e9;
		for (double z = deepBound; z <= shallowBound; z += 20.0) {
			double loss = thermoclineLossDb(z, targetDepthZ);
			double depthPref = 0.012 * (-z);
			double score = -loss + depthPref;
			if (score > bestScore) {
				bestScore = score;
				bestZ = z;
			}
		}
		return bestZ;
	}

	/**
	 * Estimates terrain occlusion dB between two 3D points (coarse step for fast tactical queries).
	 */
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
		}
		return worst;
	}

	List<Vec3> planSubRoute(double sx, double sy, double gx, double gy, double cruiseDepth) {
		List<Vec3> path = subPlanner.findPath(sx, sy, gx, gy, cruiseDepth, 0.35, 320.0);
		if (path.isEmpty()) {
			return List.of(new Vec3(gx, gy, cruiseDepth));
		}
		return path;
	}

	/**
	 * Plans up to {@code maxWaypoints} compact intermediate turn points around islands/ridges
	 * for inclusion in torpedo missionData.
	 */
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
		// Omit the final goal itself (torpedo already has targetX/Y/Z).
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
	 * Adjusts desired heading smoothly around shallow terrain and battle-area walls in ALL modes.
	 */
	double steerSafeHeading(double x, double y, double currentHeading, double desiredHeading, double currentSpeed,
			double boundaryMargin, double shallowCeiling) {
		double lookahead = 480.0 + currentSpeed * 28.0;
		double targetHdg = applyBoundaryTurn(x, y, desiredHeading, boundaryMargin);

		if (rayClearanceScore(x, y, targetHdg, lookahead, shallowCeiling) <= 0.0
				&& battleArea.distanceToBoundary(x + Math.sin(targetHdg) * 280.0,
						y + Math.cos(targetHdg) * 280.0) > 150.0) {
			return targetHdg;
		}

		double bestHdg = targetHdg;
		double bestCost = Double.POSITIVE_INFINITY;
		double[] offsetsDeg = {0, 18, -18, 36, -36, 56, -56, 78, -78, 102, -102, 130, -130, 160};
		for (double offDeg : offsetsDeg) {
			double cand = GeoMath.normalizeAngle(targetHdg + Math.toRadians(offDeg));
			double terrainPenalty = rayClearanceScore(x, y, cand, lookahead, shallowCeiling);
			double bDist = battleArea.distanceToBoundary(x + Math.sin(cand) * 450.0, y + Math.cos(cand) * 450.0);
			double wallPenalty = bDist < 220.0 ? (220.0 - bDist) * 18.0 : 0.0;
			double turnPenalty = GeoMath.angleDiffAbs(targetHdg, cand) * 180.0
					+ GeoMath.angleDiffAbs(currentHeading, cand) * 45.0;
			double cost = terrainPenalty + wallPenalty + turnPenalty;
			if (cost < bestCost) {
				bestCost = cost;
				bestHdg = cand;
			}
		}
		return bestHdg;
	}

	private double rayClearanceScore(double x, double y, double heading, double lookahead, double shallowCeiling) {
		double sinH = Math.sin(heading);
		double cosH = Math.cos(heading);
		double penalty = 0.0;
		for (double d = 80.0; d <= lookahead; d += 80.0) {
			double px = x + sinH * d;
			double py = y + cosH * d;
			double floor = terrain.elevationAt(px, py);
			if (floor > shallowCeiling) {
				double weight = 1.6 - d / (lookahead * 1.4);
				penalty += (floor - shallowCeiling + 45.0) * 12.0 * Math.max(0.4, weight);
			}
			// Check slight hull-beam shoulders too.
			double perpX = cosH * 38.0;
			double perpY = -sinH * 38.0;
			double fL = terrain.elevationAt(px - perpX, py - perpY);
			double fR = terrain.elevationAt(px + perpX, py + perpY);
			double sideWorst = Math.max(fL, fR);
			if (sideWorst > shallowCeiling + 6.0) {
				penalty += (sideWorst - shallowCeiling) * 6.0;
			}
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

	double safeTargetDepthAhead(double x, double y, double heading, double speed, double desiredDepth,
			double clearance, int hp, int startingHp) {
		double worstFloor = terrain.elevationAt(x, y);
		double sinH = Math.sin(heading);
		double cosH = Math.cos(heading);
		double reach = 320.0 + Math.max(0.0, speed) * 26.0;
		for (double d = 60.0; d <= reach; d += 60.0) {
			double fx = x + sinH * d;
			double fy = y + cosH * d;
			double f = terrain.elevationAt(fx, fy);
			if (f > worstFloor) {
				worstFloor = f;
			}
		}
		double floorLimit = worstFloor + clearance;
		if (floorLimit > -32.0) {
			// Emergency shallow crest clearance.
			return Math.min(-24.0, floorLimit);
		}
		return clampOperatingDepth(Math.max(desiredDepth, floorLimit), hp, startingHp);
	}

	boolean isNearBoundary(double x, double y, double threshold) {
		return battleArea.distanceToBoundary(x, y) < threshold;
	}

	double boundaryDistance(double x, double y) {
		return battleArea.distanceToBoundary(x, y);
	}

	double areaExtent() {
		return battleArea.extent();
	}

	boolean insideArea(double x, double y) {
		return battleArea.contains(x, y);
	}

	boolean hasThermalLayers() {
		return !thermalLayers.isEmpty();
	}
}
