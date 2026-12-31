package se.hirt.searobots.sub.geminihelium4;

import se.hirt.searobots.api.ContactEstimate;
import se.hirt.searobots.api.ExplosionEvent;
import se.hirt.searobots.api.SonarContact;
import se.hirt.searobots.api.SubmarineInput;
import se.hirt.searobots.api.Vec3;

import java.util.ArrayList;
import java.util.Iterator;
import java.util.List;

/**
 * Clean-room sensor fusion:
 * <ul>
 *   <li>4-state 2D Kalman filter ({@code [x, y, vx, vy]}) for enemy submarine tracking using active
 *       returns and passive TMA fixes.</li>
 *   <li>Passive bearing history with bearing-rate tracking and active-ping flash detection.</li>
 *   <li>Multi-torpedo threat tracker that distinguishes our own outgoing shots from incoming
 *       enemy torpedoes via dead-reckoning.</li>
 * </ul>
 */
final class ContactFusion {

	static final class OwnTorpedoRecord {
		final long launchTick;
		double x;
		double y;
		double heading;
		double speed;
		double targetX;
		double targetY;
		double targetVx;
		double targetVy;
		boolean active = true;
		double minPropSe = Double.POSITIVE_INFINITY;
		double lastPropSe = Double.NaN;
		long lastPropSeTick = -1;
		double minPingSe = Double.POSITIVE_INFINITY;
		double lastPingSe = Double.NaN;
		long lastPingSeTick = -1;

		OwnTorpedoRecord(long launchTick, double x, double y, double heading, double launchSpeed,
				double targetX, double targetY, double targetVx, double targetVy) {
			this.launchTick = launchTick;
			this.x = x;
			this.y = y;
			this.heading = heading;
			this.speed = launchSpeed;
			this.targetX = targetX;
			this.targetY = targetY;
			this.targetVx = targetVx;
			this.targetVy = targetVy;
		}

		void step(long tick, double dt) {
			double age = (tick - launchTick) / 50.0;
			targetX += targetVx * dt;
			targetY += targetVy * dt;
			// Match engine tube hold (~1s) and launch ramp toward ~22.5 m/s cruise speed.
			if (age < 1.0) {
				speed = Math.max(0.0, speed);
			} else {
				speed = Math.min(22.5, speed + 5.0 * dt);
			}
			double dist = GeoMath.dist2(x, y, targetX, targetY);
			if (age >= 1.2 && dist > 40.0) {
				double desired = GeoMath.bearingTo(x, y, targetX, targetY);
				double delta = GeoMath.shortestAngleDelta(heading, desired);
				heading = GeoMath.normalizeAngle(heading + GeoMath.clamp(delta, -0.42 * dt, 0.42 * dt));
			}
			x += Math.sin(heading) * speed * dt;
			y += Math.cos(heading) * speed * dt;
		}
	}

	static final class TorpedoThreat {
		final boolean active;
		final double bearing;
		final double range;
		final double depth;
		final double signalExcess;
		final double seRate;
		final boolean closingFast;

		TorpedoThreat(boolean active, double bearing, double range, double depth, double signalExcess,
				double seRate, boolean closingFast) {
			this.active = active;
			this.bearing = bearing;
			this.range = range;
			this.depth = depth;
			this.signalExcess = signalExcess;
			this.seRate = seRate;
			this.closingFast = closingFast;
		}
	}

	private final double maxSubSpeed;

	// 4-state Kalman filter: [x, y, vx, vy]
	private boolean hasTrack;
	private double x;
	private double y;
	private double vx;
	private double vy;
	private double z = -190.0;
	private final double[][] p = new double[4][4];

	private long lastFixTick = -10_000;
	private long lastActiveFixTick = -10_000;
	private long lastPassiveTick = -10_000;
	private double lastPassiveBearing = Double.NaN;
	private double lastPassiveSe = Double.NEGATIVE_INFINITY;
	private double prevPassiveBearing = Double.NaN;
	private long prevPassiveTick = -10_000;
	private double bearingRate = 0.0;
	private boolean enemyPingHeardThisTick;
	private long lastEnemyPingTick = -10_000;
	private double lastEstimatedSpeed = Double.NaN;

	private int estimatedEnemyHp = 1000;
	private int confirmedEnemyHits;

	// Torpedo tracking
	private final List<OwnTorpedoRecord> ownTorpedoes = new ArrayList<>();
	private double prevTorpSe = Double.NEGATIVE_INFINITY;
	private double prevTorpBearing = Double.NaN;
	private long prevTorpTick = -10_000;
	private long prevTorpSampleTick = -1;
	private int passiveTorpStreak;
	private double prevTorpRange = Double.NaN;
	private double lastActiveTorpRange = Double.NaN;
	private double lastActiveTorpBearing = Double.NaN;
	private long lastActiveTorpTick = -10_000;
	private long lastHitReportTick = -10_000;
	private int activeOwnTorpsCount;

	ContactFusion(double maxSubSpeed) {
		this.maxSubSpeed = maxSubSpeed;
	}

	void reset(int startingHp) {
		hasTrack = false;
		x = 0.0;
		y = 0.0;
		vx = 0.0;
		vy = 0.0;
		z = -190.0;
		for (int i = 0; i < 4; i++) {
			for (int j = 0; j < 4; j++) {
				p[i][j] = 0.0;
			}
		}
		lastFixTick = -10_000;
		lastActiveFixTick = -10_000;
		lastPassiveTick = -10_000;
		lastPassiveBearing = Double.NaN;
		lastPassiveSe = Double.NEGATIVE_INFINITY;
		prevPassiveBearing = Double.NaN;
		prevPassiveTick = -10_000;
		bearingRate = 0.0;
		enemyPingHeardThisTick = false;
		lastEnemyPingTick = -10_000;
		lastEstimatedSpeed = Double.NaN;
		estimatedEnemyHp = startingHp;
		confirmedEnemyHits = 0;
		ownTorpedoes.clear();
		prevTorpSe = Double.NEGATIVE_INFINITY;
		prevTorpBearing = Double.NaN;
		prevTorpTick = -10_000;
		prevTorpSampleTick = -1;
		passiveTorpStreak = 0;
		prevTorpRange = Double.NaN;
		lastActiveTorpRange = Double.NaN;
		lastActiveTorpBearing = Double.NaN;
		lastActiveTorpTick = -10_000;
		lastHitReportTick = -10_000;
		activeOwnTorpsCount = 0;
	}

	void registerOwnLaunch(long tick, double sx, double sy, double heading, double subSpeed,
			double tx, double ty, double tvx, double tvy) {
		double launchSpd = Math.max(3.0, Math.max(0.0, subSpeed) + 3.0);
		ownTorpedoes.add(new OwnTorpedoRecord(tick, sx, sy, heading, launchSpd, tx, ty, tvx, tvy));
	}

	int activeOwnTorpedoes() {
		return activeOwnTorpsCount;
	}

	long lastOwnLaunchTick() {
		if (ownTorpedoes.isEmpty()) {
			return -10_000;
		}
		return ownTorpedoes.getLast().launchTick;
	}

	TorpedoThreat update(SubmarineInput input) {
		long tick = input.tick();
		double dt = input.deltaTimeSeconds();
		Vec3 selfPos = input.self().pose().position();
		enemyPingHeardThisTick = false;

		// Predict Kalman track forward.
		if (hasTrack) {
			predict(dt);
			// Expire track after 70s without any positional fix and 45s without passive contact.
			if (tick - lastFixTick > 70 * 50 && tick - lastPassiveTick > 45 * 50) {
				hasTrack = false;
			}
		}

		// Dead-reckon own torpedoes (expire after fuel life 245s).
		int aliveOwn = 0;
		for (Iterator<OwnTorpedoRecord> it = ownTorpedoes.iterator(); it.hasNext();) {
			OwnTorpedoRecord r = it.next();
			r.step(tick, dt);
			if (tick - r.launchTick > 245 * 50 || !r.active) {
				it.remove();
			} else {
				aliveOwn++;
			}
		}
		activeOwnTorpsCount = aliveOwn;

		// Process explosion events to track hits & mark the matching dead-reckoned own torpedo.
		for (ExplosionEvent ev : input.explosionEvents()) {
			if (ev.ownTorpedo()) {
				removeClosestOwnTorpedo(selfPos, ev);
				if (ev.submarineHit() && ev.rangeMetres() > 140.0) {
					confirmedEnemyHits++;
					estimatedEnemyHp = Math.max(0, estimatedEnemyHp - 750);
					lastHitReportTick = tick;
					// Update track gently to explosion coordinates if stale.
					if (!hasTrack || tick - lastActiveFixTick > 150) {
						double ex = selfPos.x() + Math.sin(ev.bearing()) * ev.rangeMetres();
						double ey = selfPos.y() + Math.cos(ev.bearing()) * ev.rangeMetres();
						seedOrUpdatePosition(ex, ey, 45.0, tick, false);
					}
				}
			}
		}

		// Select best active & passive submarine contacts with 1-to-1 own-torpedo matching so an
		// outgoing own torpedo NEVER masks multiple incoming counter-fire torpedoes, while separate
		// prop/ping slots let a single own torpedo emit BOTH propulsion noise and an active ping!
		boolean[] ownActiveMatched = new boolean[ownTorpedoes.size()];
		boolean[] ownPropMatched = new boolean[ownTorpedoes.size()];
		boolean[] ownPingMatched = new boolean[ownTorpedoes.size()];
		SonarContact bestActiveSub = null;
		SonarContact bestActiveTorp = null;
		for (SonarContact c : input.activeSonarReturns()) {
			if (c.classification() == SonarContact.Classification.TORPEDO) {
				if (!matchOwnTorpedo(tick, selfPos, c, true, ownActiveMatched)) {
					if (bestActiveTorp == null || c.range() < bestActiveTorp.range()) {
						bestActiveTorp = c;
					}
				}
			} else if (c.range() > 20.0) {
				if (bestActiveSub == null || c.signalExcess() > bestActiveSub.signalExcess()) {
					bestActiveSub = c;
				}
			}
		}

		SonarContact bestPassiveSub = null;
		SonarContact bestPassiveTorp = null;
		for (SonarContact c : input.sonarContacts()) {
			if (c.classification() == SonarContact.Classification.TORPEDO) {
				boolean isPing = c.isActive() || c.signalExcess() >= 62.0;
				if (!matchOwnTorpedo(tick, selfPos, c, false, isPing ? ownPingMatched : ownPropMatched)) {
					if (bestPassiveTorp == null || c.signalExcess() > bestPassiveTorp.signalExcess()) {
						bestPassiveTorp = c;
					}
				}
			} else {
				if (bestPassiveSub == null || c.signalExcess() > bestPassiveSub.signalExcess()) {
					bestPassiveSub = c;
				}
			}
		}

		// Fuse active submarine return (highest quality).
		if (bestActiveSub != null) {
			double r = bestActiveSub.range();
			double b = bestActiveSub.bearing();
			double mx = selfPos.x() + Math.sin(b) * r;
			double my = selfPos.y() + Math.cos(b) * r;
			if (Double.isFinite(bestActiveSub.estimatedDepth())) {
				z = hasTrack ? (0.3 * z + 0.7 * bestActiveSub.estimatedDepth()) : bestActiveSub.estimatedDepth();
			}
			if (Double.isFinite(bestActiveSub.estimatedSpeed()) && bestActiveSub.estimatedSpeed() >= 0.0) {
				lastEstimatedSpeed = bestActiveSub.estimatedSpeed();
			}
			double sigmaR = Math.max(8.0, bestActiveSub.rangeUncertainty() > 0 ? bestActiveSub.rangeUncertainty() : r * 0.02);
			double sigmaB = Math.max(Math.toRadians(0.35), bestActiveSub.bearingUncertainty());
			updatePolar(mx, my, b, r, sigmaR, sigmaB, tick, true);
			lastPassiveBearing = b;
			lastPassiveTick = tick;
			lastPassiveSe = bestActiveSub.signalExcess();
		}

		// Fuse passive submarine contact.
		if (bestPassiveSub != null) {
			double b = bestPassiveSub.bearing();
			double se = bestPassiveSub.signalExcess();
			if (se > 95.0) {
				enemyPingHeardThisTick = true;
				lastEnemyPingTick = tick;
			}
			if (Double.isFinite(bestPassiveSub.estimatedSpeed()) && bestPassiveSub.estimatedSpeed() >= 0.0) {
				if (tick - lastActiveFixTick > 150) {
					lastEstimatedSpeed = bestPassiveSub.estimatedSpeed();
				}
			}
			if (!Double.isNaN(prevPassiveBearing) && tick - prevPassiveTick >= 25) {
				double dtB = (tick - prevPassiveTick) / 50.0;
				double rate = GeoMath.shortestAngleDelta(prevPassiveBearing, b) / dtB;
				bearingRate = 0.7 * bearingRate + 0.3 * rate;
				prevPassiveBearing = b;
				prevPassiveTick = tick;
			} else if (Double.isNaN(prevPassiveBearing)) {
				prevPassiveBearing = b;
				prevPassiveTick = tick;
			}
			lastPassiveBearing = b;
			lastPassiveTick = tick;
			lastPassiveSe = se;

			// If passive contact carries a usable TMA range solution and no very fresh active fix, fuse weakly.
			if (bestActiveSub == null && bestPassiveSub.range() > 50.0 && bestPassiveSub.rangeUncertainty() > 0.0
					&& bestPassiveSub.rangeUncertainty() < 1500.0 && tick - lastActiveFixTick > 350) {
				double r = bestPassiveSub.range();
				double mx = selfPos.x() + Math.sin(b) * r;
				double my = selfPos.y() + Math.cos(b) * r;
				double sigmaR = Math.max(90.0, bestPassiveSub.rangeUncertainty() * 1.4);
				double sigmaB = Math.max(Math.toRadians(1.0), bestPassiveSub.bearingUncertainty() * 1.3);
				updatePolar(mx, my, b, r, sigmaR, sigmaB, tick, false);
			}
		}

		// Evaluate most dangerous incoming torpedo threat.
		return evaluateThreat(tick, bestActiveTorp, bestPassiveTorp);
	}

	private void removeClosestOwnTorpedo(Vec3 selfPos, ExplosionEvent ev) {
		if (ownTorpedoes.isEmpty()) {
			return;
		}
		int bestIdx = 0;
		double bestErr = Double.POSITIVE_INFINITY;
		double ex = selfPos.x() + Math.sin(ev.bearing()) * ev.rangeMetres();
		double ey = selfPos.y() + Math.cos(ev.bearing()) * ev.rangeMetres();
		for (int i = 0; i < ownTorpedoes.size(); i++) {
			OwnTorpedoRecord r = ownTorpedoes.get(i);
			double err = GeoMath.dist2(r.x, r.y, ex, ey);
			if (err < bestErr) {
				bestErr = err;
				bestIdx = i;
			}
		}
		ownTorpedoes.remove(bestIdx);
		activeOwnTorpsCount = Math.max(0, activeOwnTorpsCount - 1);
	}

	private boolean matchOwnTorpedo(long tick, Vec3 selfPos, SonarContact c, boolean active, boolean[] used) {
		if (ownTorpedoes.isEmpty()) {
			return false;
		}
		int bestIdx = -1;
		double bestMetric = Double.POSITIVE_INFINITY;
		for (int i = 0; i < ownTorpedoes.size(); i++) {
			if (used[i]) {
				continue;
			}
			OwnTorpedoRecord rec = ownTorpedoes.get(i);
			long age = tick - rec.launchTick;
			double ageSec = age / 50.0;
			if (age > 245 * 50) {
				continue;
			}
			double predBrg = GeoMath.bearingTo(selfPos.x(), selfPos.y(), rec.x, rec.y);
			double predDist = GeoMath.dist2(selfPos.x(), selfPos.y(), rec.x, rec.y);
			double bErr = GeoMath.angleDiffAbs(predBrg, c.bearing());
			if (active && c.range() > 0) {
				double ex = selfPos.x() + Math.sin(c.bearing()) * c.range();
				double ey = selfPos.y() + Math.cos(c.bearing()) * c.range();
				double posErr = GeoMath.dist2(ex, ey, rec.x, rec.y);
				double dErr = Math.abs(c.range() - predDist);
				if ((ageSec < 12.0 && posErr < 200.0)
						|| (bErr < Math.toRadians(22.0) && dErr < Math.max(260.0, ageSec * 14.0))) {
					if (posErr < bestMetric) {
						bestMetric = posErr;
						bestIdx = i;
					}
				}
			} else if (ageSec < 16.0) {
				// Never let an earlier own-torp contact poison the early-flight window!
				double tolDeg = ageSec < 6.0 ? 50.0 : 26.0;
				if (bErr < Math.toRadians(tolDeg) && bErr < bestMetric) {
					bestMetric = bErr;
					bestIdx = i;
				}
			} else if (bErr < Math.toRadians(26.0)) {
				// Long-range outgoing own torpedo (16..245s): track prop noise (~10-40 dB) and
				// active sonar pings (~75-125 dB, isActive()==true) SEPARATELY so our own torpedo's
				// 220 dB ping NEVER trips the propulsion baseline!
				double se = c.signalExcess();
				boolean isPing = c.isActive() || se >= 62.0;
				boolean notSpiking;
				if (isPing) {
					notSpiking = !Double.isFinite(rec.minPingSe)
							? (rec.lastPingSeTick < 0)
							: (se <= rec.minPingSe + 8.0);
					if (notSpiking && rec.lastPingSeTick >= 0 && tick - rec.lastPingSeTick >= 40) {
						double dt = (tick - rec.lastPingSeTick) / 50.0;
						if ((se - rec.lastPingSe) / dt > 0.80) {
							notSpiking = false;
						}
					}
				} else {
					notSpiking = !Double.isFinite(rec.minPropSe)
							? (rec.lastPropSeTick < 0)
							: (se <= rec.minPropSe + 3.5);
					if (notSpiking && rec.lastPropSeTick >= 0 && tick - rec.lastPropSeTick >= 40) {
						double dt = (tick - rec.lastPropSeTick) / 50.0;
						if ((se - rec.lastPropSe) / dt > 0.30) {
							notSpiking = false;
						}
					}
				}
				if (notSpiking && bErr < bestMetric) {
					bestMetric = bErr;
					bestIdx = i;
				}
			}
		}
		if (bestIdx >= 0) {
			used[bestIdx] = true;
			if (!active) {
				OwnTorpedoRecord rec = ownTorpedoes.get(bestIdx);
				double ageSec = (tick - rec.launchTick) / 50.0;
				double se = c.signalExcess();
				boolean isPing = c.isActive() || se >= 62.0;
				if (ageSec >= 8.0) {
					if (isPing) {
						if (se < rec.minPingSe) {
							rec.minPingSe = se;
						}
						if (rec.lastPingSeTick < 0 || tick - rec.lastPingSeTick >= 50) {
							rec.lastPingSe = se;
							rec.lastPingSeTick = tick;
						}
					} else {
						if (se < rec.minPropSe) {
							rec.minPropSe = se;
						}
						if (rec.lastPropSeTick < 0 || tick - rec.lastPropSeTick >= 50) {
							rec.lastPropSe = se;
							rec.lastPropSeTick = tick;
						}
					}
				}
			}
			return true;
		}
		return false;
	}

	private TorpedoThreat evaluateThreat(long tick, SonarContact activeTorp, SonarContact passiveTorp) {
		if (activeTorp == null && passiveTorp == null) {
			if (tick - prevTorpTick > 100) {
				passiveTorpStreak = 0;
			}
			return null;
		}
		if (activeTorp != null) {
			double r = activeTorp.range();
			double se = activeTorp.signalExcess();
			double seRate = 0.0;
			boolean closing = r < 2_500.0;
			if (prevTorpSampleTick >= 0 && tick - prevTorpSampleTick >= 40) {
				double dt = (tick - prevTorpSampleTick) / 50.0;
				seRate = (se - prevTorpSe) / dt;
				if (!Double.isNaN(prevTorpRange)) {
					closing = (r < prevTorpRange - 3.0) || (r < 1_600.0 && r <= prevTorpRange + 4.0);
				}
				prevTorpSe = se;
				prevTorpRange = r;
				prevTorpBearing = activeTorp.bearing();
				prevTorpSampleTick = tick;
			} else if (prevTorpSampleTick < 0 || tick - prevTorpSampleTick > 250) {
				prevTorpSe = se;
				prevTorpRange = r;
				prevTorpBearing = activeTorp.bearing();
				prevTorpSampleTick = tick;
			}
			prevTorpTick = tick;
			lastActiveTorpRange = r;
			lastActiveTorpBearing = activeTorp.bearing();
			lastActiveTorpTick = tick;
			passiveTorpStreak++;
			double depth = Double.isFinite(activeTorp.estimatedDepth()) ? activeTorp.estimatedDepth() : Double.NaN;
			return new TorpedoThreat(true, activeTorp.bearing(), r, depth, se, seRate, closing);
		}
		double se = passiveTorp.signalExcess();
		double brg = passiveTorp.bearing();
		double seRate = 0.0;
		double brgRate = 0.0;
		if (prevTorpSampleTick >= 0 && tick - prevTorpSampleTick >= 40) {
			double dt = (tick - prevTorpSampleTick) / 50.0;
			seRate = (se - prevTorpSe) / dt;
			brgRate = !Double.isNaN(prevTorpBearing) ? GeoMath.angleDiffAbs(prevTorpBearing, brg) / dt : 0.0;
			prevTorpSe = se;
			prevTorpBearing = brg;
			prevTorpRange = Double.NaN;
			prevTorpSampleTick = tick;
		} else if (prevTorpSampleTick < 0 || tick - prevTorpSampleTick > 250) {
			prevTorpSe = se;
			prevTorpBearing = brg;
			prevTorpRange = Double.NaN;
			prevTorpSampleTick = tick;
		}
		prevTorpTick = tick;
		passiveTorpStreak++;
		// In 1v1, any non-own torpedo contact persisting >= 10 ticks (0.2s) is an enemy launch!
		// Don't wait 50+ seconds for SE>48 dB before reacting!
		boolean isThreat = passiveTorpStreak >= 10 || se >= 28.0 || (se >= 18.0 && seRate > 0.15)
				|| (se >= 22.0 && brgRate < Math.toRadians(3.0));
		return new TorpedoThreat(false, brg, -1.0, Double.NaN, se, seRate, isThreat);
	}

	private void predict(double dt) {
		// x += vx*dt; y += vy*dt
		x += vx * dt;
		y += vy * dt;

		// F * P * F^T + Q (constant-velocity model with maneuvering acceleration noise).
		double p00 = p[0][0], p01 = p[0][1], p02 = p[0][2], p03 = p[0][3];
		double p11 = p[1][1], p12 = p[1][2], p13 = p[1][3];
		double p22 = p[2][2], p23 = p[2][3];
		double p33 = p[3][3];

		double dt2 = dt * dt;
		double accelVar = 0.28 * 0.28; // submarine maneuvering accel ~0.28 m/s^2 std
		double qPos = 0.25 * dt2 * dt2 * accelVar + 0.05 * dt;
		double qVel = dt2 * accelVar + 0.04 * dt;

		p[0][0] = p00 + 2.0 * dt * p02 + dt2 * p22 + qPos;
		p[0][1] = p01 + dt * (p03 + p12) + dt2 * p23;
		p[0][2] = p02 + dt * p22;
		p[0][3] = p03 + dt * p23;

		p[1][0] = p[0][1];
		p[1][1] = p11 + 2.0 * dt * p13 + dt2 * p33 + qPos;
		p[1][2] = p12 + dt * p23;
		p[1][3] = p13 + dt * p33;

		p[2][0] = p[0][2];
		p[2][1] = p[1][2];
		p[2][2] = p22 + qVel;
		p[2][3] = p23;

		p[3][0] = p[0][3];
		p[3][1] = p[1][3];
		p[3][2] = p[2][3];
		p[3][3] = p33 + qVel;
	}

	private void seedOrUpdatePosition(double mx, double my, double sigmaPos, long tick, boolean active) {
		double rVar = sigmaPos * sigmaPos;
		if (!hasTrack) {
			hasTrack = true;
			x = mx;
			y = my;
			vx = 0.0;
			vy = 0.0;
			for (int i = 0; i < 4; i++) {
				for (int j = 0; j < 4; j++) {
					p[i][j] = 0.0;
				}
			}
			p[0][0] = rVar;
			p[1][1] = rVar;
			p[2][2] = 64.0;
			p[3][3] = 64.0;
		} else {
			updateCartesian(mx, my, rVar, 0.0, rVar);
		}
		lastFixTick = tick;
		if (active) {
			lastActiveFixTick = tick;
		}
	}

	private void updatePolar(double mx, double my, double bearing, double range, double sigmaR, double sigmaB,
			long tick, boolean active) {
		double sinB = Math.sin(bearing);
		double cosB = Math.cos(bearing);
		double varR = sigmaR * sigmaR;
		double sigmaT = Math.max(6.0, range * sigmaB);
		double varT = sigmaT * sigmaT;

		// Rotate covariance from radial/transverse to world (x=east, y=north).
		double rxx = varR * sinB * sinB + varT * cosB * cosB;
		double ryy = varR * cosB * cosB + varT * sinB * sinB;
		double rxy = (varR - varT) * sinB * cosB;

		if (!hasTrack || (active && tick - lastFixTick > 1500)) {
			hasTrack = true;
			x = mx;
			y = my;
			vx = 0.0;
			vy = 0.0;
			for (int i = 0; i < 4; i++) {
				for (int j = 0; j < 4; j++) {
					p[i][j] = 0.0;
				}
			}
			p[0][0] = rxx;
			p[0][1] = rxy;
			p[1][0] = rxy;
			p[1][1] = ryy;
			p[2][2] = 81.0;
			p[3][3] = 81.0;
		} else {
			updateCartesian(mx, my, rxx, rxy, ryy);
		}

		// Clamp physically impossible velocity spikes.
		double spd = Math.hypot(vx, vy);
		if (spd > maxSubSpeed * 1.05) {
			double scale = (maxSubSpeed * 1.05) / spd;
			vx *= scale;
			vy *= scale;
		}

		lastFixTick = tick;
		if (active) {
			lastActiveFixTick = tick;
		}
	}

	private void updateCartesian(double mx, double my, double rxx, double rxy, double ryy) {
		double innovX = mx - x;
		double innovY = my - y;

		double s00 = p[0][0] + rxx;
		double s01 = p[0][1] + rxy;
		double s11 = p[1][1] + ryy;
		double det = s00 * s11 - s01 * s01;
		if (Math.abs(det) < 1e-9) {
			return;
		}
		double inv00 = s11 / det;
		double inv01 = -s01 / det;
		double inv11 = s00 / det;

		// K = P_(:,0:1) * S^-1
		double[] k0 = new double[4];
		double[] k1 = new double[4];
		for (int i = 0; i < 4; i++) {
			double pi0 = p[i][0];
			double pi1 = p[i][1];
			k0[i] = pi0 * inv00 + pi1 * inv01;
			k1[i] = pi0 * inv01 + pi1 * inv11;
		}

		x += k0[0] * innovX + k1[0] * innovY;
		y += k0[1] * innovX + k1[1] * innovY;
		vx += k0[2] * innovX + k1[2] * innovY;
		vy += k0[3] * innovX + k1[3] * innovY;

		// P = (I - K*H) * P
		double[][] nextP = new double[4][4];
		for (int i = 0; i < 4; i++) {
			for (int j = 0; j < 4; j++) {
				nextP[i][j] = p[i][j] - (k0[i] * p[0][j] + k1[i] * p[1][j]);
			}
		}
		// Symmetrize for numerical stability.
		for (int i = 0; i < 4; i++) {
			for (int j = i; j < 4; j++) {
				double v = 0.5 * (nextP[i][j] + nextP[j][i]);
				p[i][j] = v;
				p[j][i] = v;
			}
		}
	}

	boolean hasTrack() {
		return hasTrack;
	}

	double targetX() {
		return x;
	}

	double targetY() {
		return y;
	}

	double targetZ() {
		return z;
	}

	double targetVx() {
		return vx;
	}

	double targetVy() {
		return vy;
	}

	double targetSpeed() {
		return Math.hypot(vx, vy);
	}

	double targetHeading() {
		return GeoMath.normalizeAngle(Math.atan2(vx, vy));
	}

	double uncertaintyRadius() {
		return hasTrack ? Math.sqrt(Math.max(0.0, p[0][0] + p[1][1])) : 5_000.0;
	}

	double velocityUncertainty() {
		return hasTrack ? Math.sqrt(Math.max(0.0, p[2][2] + p[3][3])) : 15.0;
	}

	double secondsSinceFix(long tick) {
		return (tick - lastFixTick) / 50.0;
	}

	double secondsSinceActiveFix(long tick) {
		return (tick - lastActiveFixTick) / 50.0;
	}

	double secondsSincePassive(long tick) {
		return (tick - lastPassiveTick) / 50.0;
	}

	double lastPassiveBearing() {
		return lastPassiveBearing;
	}

	double lastPassiveSe() {
		return lastPassiveSe;
	}

	double bearingRate() {
		return bearingRate;
	}

	boolean enemyPingHeardThisTick() {
		return enemyPingHeardThisTick;
	}

	long lastEnemyPingTick() {
		return lastEnemyPingTick;
	}

	double lastEstimatedSpeed() {
		return lastEstimatedSpeed;
	}

	double estimatedTorpedoRange(long tick, TorpedoThreat threat, boolean currentlyTailRunning) {
		if (threat != null && threat.active) {
			return threat.range;
		}
		if (lastActiveTorpTick >= 0 && !Double.isNaN(lastActiveTorpRange)) {
			long ageTicks = tick - lastActiveTorpTick;
			// Must exceed the 15s (750-tick) active sonar cooldown so TAIL_RUN never drops out mid-ping!
			if (ageTicks >= 0 && ageTicks <= 20 * 50) {
				// Worst-case closing rate: 8.5 m/s while tail-running at 15 m/s, else 23 m/s.
				double rate = currentlyTailRunning ? 8.5 : 23.0;
				return Math.max(0.0, lastActiveTorpRange - rate * (ageTicks / 50.0));
			}
		}
		return -1.0;
	}

	double lastActiveTorpBearing(long tick) {
		if (lastActiveTorpTick >= 0 && tick - lastActiveTorpTick <= 20 * 50 && !Double.isNaN(lastActiveTorpBearing)) {
			return lastActiveTorpBearing;
		}
		return Double.NaN;
	}

	int estimatedEnemyHp() {
		return estimatedEnemyHp;
	}

	int confirmedEnemyHits() {
		return confirmedEnemyHits;
	}

	long lastHitReportTick() {
		return lastHitReportTick;
	}

	double solutionQuality(long tick) {
		if (!hasTrack) {
			return 0.0;
		}
		double age = secondsSinceFix(tick);
		double u = uncertaintyRadius();
		double qPos = GeoMath.clamp(1.0 - u / 800.0, 0.0, 1.0);
		double qAge = GeoMath.clamp(1.0 - age / 30.0, 0.0, 1.0);
		return 0.65 * qPos + 0.35 * qAge;
	}

	ContactEstimate toContactEstimate(long tick) {
		double age = Math.min(secondsSinceFix(tick), secondsSincePassive(tick));
		double alive = GeoMath.clamp(1.0 - age / 60.0, 0.05, 1.0);
		return new ContactEstimate(x, y, solutionQuality(tick), alive, uncertaintyRadius(),
				targetHeading(), targetSpeed(), "HL-enemy");
	}
}
