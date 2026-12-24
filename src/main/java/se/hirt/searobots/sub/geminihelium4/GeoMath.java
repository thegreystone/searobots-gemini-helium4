package se.hirt.searobots.sub.geminihelium4;

/**
 * Clean-room geometric, angular, and intercept math utilities.
 * <p>
 * SeaRobots conventions: {@code +x} east, {@code +y} north, {@code z} negative depth (m),
 * heading/bearing in radians clockwise from north ({@code 0 = +y}, {@code pi/2 = +x}).
 */
final class GeoMath {

	static final double TWO_PI = 2.0 * Math.PI;
	static final double HALF_PI = 0.5 * Math.PI;

	private GeoMath() {
	}

	static double normalizeAngle(double radians) {
		if (!Double.isFinite(radians)) {
			return 0.0;
		}
		double a = radians % TWO_PI;
		return a < 0.0 ? a + TWO_PI : a;
	}

	static double shortestAngleDelta(double from, double to) {
		if (!Double.isFinite(from) || !Double.isFinite(to)) {
			return 0.0;
		}
		double diff = (to - from) % TWO_PI;
		if (diff > Math.PI) {
			diff -= TWO_PI;
		} else if (diff < -Math.PI) {
			diff += TWO_PI;
		}
		return diff;
	}

	static double bearingTo(double fromX, double fromY, double toX, double toY) {
		return normalizeAngle(Math.atan2(toX - fromX, toY - fromY));
	}

	static double dist2(double x1, double y1, double x2, double y2) {
		return Math.hypot(x2 - x1, y2 - y1);
	}

	static double dist3(double x1, double y1, double z1, double x2, double y2, double z2) {
		double dx = x2 - x1;
		double dy = y2 - y1;
		double dz = z2 - z1;
		return Math.sqrt(dx * dx + dy * dy + dz * dz);
	}

	static double clamp(double value, double min, double max) {
		if (!Double.isFinite(value)) {
			return 0.5 * (min + max);
		}
		return Math.clamp(value, min, max);
	}

	/**
	 * Exact 2D constant-velocity intercept time solver.
	 * Returns positive time {@code t} (capped at {@code maxLeadSeconds}) solving
	 * {@code |r + v*t| = speed*t}, or a clamped fallback if unsolvable.
	 */
	static double solveInterceptTime(double rx, double ry, double tvx, double tvy, double interceptorSpeed,
			double maxLeadSeconds) {
		double d = Math.hypot(rx, ry);
		if (d < 1.0 || interceptorSpeed <= 0.1) {
			return 0.0;
		}
		double v2 = tvx * tvx + tvy * tvy;
		double s2 = interceptorSpeed * interceptorSpeed;
		double a = v2 - s2;
		double b = 2.0 * (rx * tvx + ry * tvy);
		double c = rx * rx + ry * ry;

		double t;
		if (Math.abs(a) < 1e-6) {
			t = b < -1e-6 ? -c / b : d / interceptorSpeed;
		} else {
			double disc = b * b - 4.0 * a * c;
			if (disc < 0.0) {
				t = d / interceptorSpeed;
			} else {
				double sqrtDisc = Math.sqrt(disc);
				double t1 = (-b - sqrtDisc) / (2.0 * a);
				double t2 = (-b + sqrtDisc) / (2.0 * a);
				if (t1 > 0.05 && t2 > 0.05) {
					t = Math.min(t1, t2);
				} else if (t1 > 0.05) {
					t = t1;
				} else if (t2 > 0.05) {
					t = t2;
				} else {
					t = d / interceptorSpeed;
				}
			}
		}
		return clamp(t, 0.0, maxLeadSeconds);
	}

	static double angleDiffAbs(double a, double b) {
		return Math.abs(shortestAngleDelta(a, b));
	}
}
