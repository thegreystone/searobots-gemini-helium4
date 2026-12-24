package se.hirt.searobots.sub.geminihelium4;

import se.hirt.searobots.api.ContactEstimate;
import se.hirt.searobots.api.ExplosionEvent;
import se.hirt.searobots.api.SonarContact;
import se.hirt.searobots.api.SubmarineInput;
import se.hirt.searobots.api.Vec3;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Compact serializer/parser for own-submarine to own-torpedo launch mission data.
 * Stays well under the engine's 4096-character limit.
 */
final class TorpedoMission {

	final double targetX;
	final double targetY;
	final double targetZ;
	final double targetVx;
	final double targetVy;
	final double parentX;
	final double parentY;
	final double parentZ;
	final double parentVx;
	final double parentVy;
	final double evadeHeading;
	final double evadeSpeed;
	final long launchTick;
	final double silentUntilRange;
	final double targetFuseRadius;
	final double lateralBias;
	final List<double[]> waypoints;

	TorpedoMission(double targetX, double targetY, double targetZ, double targetVx, double targetVy,
			double parentX, double parentY, double parentZ, double parentVx, double parentVy,
			double evadeHeading, double evadeSpeed, long launchTick,
			double silentUntilRange, double targetFuseRadius, double lateralBias, List<double[]> waypoints) {
		this.targetX = targetX;
		this.targetY = targetY;
		this.targetZ = targetZ;
		this.targetVx = targetVx;
		this.targetVy = targetVy;
		this.parentX = parentX;
		this.parentY = parentY;
		this.parentZ = parentZ;
		this.parentVx = parentVx;
		this.parentVy = parentVy;
		this.evadeHeading = evadeHeading;
		this.evadeSpeed = evadeSpeed;
		this.launchTick = launchTick;
		this.silentUntilRange = silentUntilRange;
		this.targetFuseRadius = targetFuseRadius;
		this.lateralBias = lateralBias;
		this.waypoints = waypoints != null ? waypoints : List.of();
	}

	String encode() {
		StringBuilder sb = new StringBuilder(192);
		sb.append(String.format(Locale.ROOT,
				"H4;%.1f,%.1f,%.1f,%.2f,%.2f;%.1f,%.1f,%.1f,%.2f,%.2f,%.4f,%.2f;%d,%.0f,%.1f,%.1f;",
				targetX, targetY, targetZ, targetVx, targetVy,
				parentX, parentY, parentZ, parentVx, parentVy, evadeHeading, evadeSpeed,
				launchTick, silentUntilRange, targetFuseRadius, lateralBias));
		for (int i = 0; i < waypoints.size(); i++) {
			if (i > 0) {
				sb.append('|');
			}
			double[] wp = waypoints.get(i);
			sb.append(String.format(Locale.ROOT, "%.1f,%.1f", wp[0], wp[1]));
		}
		return sb.toString();
	}

	static TorpedoMission decode(String raw) {
		if (raw == null || raw.isBlank()) {
			return null;
		}
		String[] sections = raw.split(";", -1);
		if (sections.length < 4 || !"H4".equals(sections[0])) {
			return null;
		}
		try {
			String[] t = sections[1].split(",");
			String[] p = sections[2].split(",");
			String[] m = sections[3].split(",");
			if (t.length < 5 || p.length < 7 || m.length < 4) {
				return null;
			}
			List<double[]> wps = new ArrayList<>();
			if (sections.length >= 5 && !sections[4].isBlank()) {
				for (String token : sections[4].split("\\|")) {
					String[] xy = token.split(",");
					if (xy.length >= 2) {
						double wx = Double.parseDouble(xy[0]);
						double wy = Double.parseDouble(xy[1]);
						if (Double.isFinite(wx) && Double.isFinite(wy)) {
							wps.add(new double[]{wx, wy});
						}
					}
				}
			}
			return new TorpedoMission(
					Double.parseDouble(t[0]), Double.parseDouble(t[1]), Double.parseDouble(t[2]),
					Double.parseDouble(t[3]), Double.parseDouble(t[4]),
					Double.parseDouble(p[0]), Double.parseDouble(p[1]), Double.parseDouble(p[2]),
					Double.parseDouble(p[3]), Double.parseDouble(p[4]),
					Double.parseDouble(p[5]), Double.parseDouble(p[6]),
					Long.parseLong(m[0]), Double.parseDouble(m[1]),
					Double.parseDouble(m[2]), Double.parseDouble(m[3]),
					wps);
		} catch (RuntimeException ignored) {
			return null;
		}
	}

	/**
	 * Predicts parent submarine position {@code elapsedSeconds} after launch so the torpedo can
	 * exclude its launcher cleanly without external communication.
	 */
	double[] predictParentPosition(double elapsedSeconds) {
		double t = Math.max(0.0, elapsedSeconds);
		double straightLeg = 6.0;
		if (t <= straightLeg) {
			return new double[]{parentX + parentVx * t, parentY + parentVy * t, parentZ};
		}
		double bx = parentX + parentVx * straightLeg;
		double by = parentY + parentVy * straightLeg;
		double rem = t - straightLeg;
		// Smoothly assume parent reached its committed clear-bearing course.
		double evx = Math.sin(evadeHeading) * evadeSpeed;
		double evy = Math.cos(evadeHeading) * evadeSpeed;
		return new double[]{bx + evx * rem, by + evy * rem, parentZ};
	}

	/**
	 * Helper used by both Submarine and Torpedo to filter out torpedo-class echoes safely.
	 */
	static boolean isSubmarineCandidate(SonarContact c) {
		return c.classification() != SonarContact.Classification.TORPEDO;
	}
}
