package se.hirt.searobots.sub.geminihelium4;

import se.hirt.searobots.api.FiringSolution;
import se.hirt.searobots.api.MatchConfig;
import se.hirt.searobots.api.MatchContext;
import se.hirt.searobots.api.MatchResult;
import se.hirt.searobots.api.Pose;
import se.hirt.searobots.api.Purpose;
import se.hirt.searobots.api.StrategicWaypoint;
import se.hirt.searobots.api.SubmarineController;
import se.hirt.searobots.api.SubmarineInput;
import se.hirt.searobots.api.SubmarineOutput;
import se.hirt.searobots.api.TorpedoController;
import se.hirt.searobots.api.TorpedoLaunchCommand;
import se.hirt.searobots.api.Vec3;
import se.hirt.searobots.api.Waypoint;

import java.util.ArrayList;
import java.util.List;

/**
 * Clean-room Google Gemini Helium 4 submarine controller ({@code HL}).
 * <p>
 * Core principles:
 * <ul>
 *   <li>Physics-aware acoustic stealth: stays deep below surface noise and below cavitation speed,
 *       uses thermocline barriers when evading/reloading and ducting when listening.</li>
 *   <li>2D Kalman sensor fusion over active pings &amp; passive TMA with ping-flash awareness.</li>
 *   <li>All-mode terrain avoidance (A* route planning + local multi-ray steering + keel safety).</li>
 *   <li>Acoustic-aware torpedo evasion with ridge/thermocline exploitation and terminal jink.</li>
 *   <li>Disciplined fire control: double-ping velocity lock, terrain-routed torpedo waypoints,
 *       small proximity fuse for high damage, and committed post-launch FFI clear turn.</li>
 * </ul>
 */
public final class GeminiHelium4Sub implements SubmarineController {

	// ── Identity ─────────────────────────────────────────────────────

	public static final String DISPLAY_NAME = "Gemini Helium 4";
	public static final String SHORT_NAME = "HL";

	// ── Tactical & Tuning Constants (iterated empirically) ───────────

	private static final double DEFAULT_FUSE_RADIUS = 5.0;
	private static final double SALVO_SECOND_FUSE_RADIUS = 13.5;
	private static final double FINISHER_FUSE_RADIUS = 15.5;
	private static final double MIN_FIRE_RANGE = 320.0;
	private static final double MAX_FIRE_RANGE = 4_350.0;
	private static final double SALVO_MIN_RANGE = 950.0;
	private static final double SALVO_MAX_RANGE = 3_400.0;
	private static final double TERMINAL_JINK_RANGE = 340.0;
	private static final double FIRE_ALIGN_RAD = Math.toRadians(80.0);
	private static final double CRANK_ANGLE_DEG = 68.0;
	private static final double MAX_FIRE_UNCERTAINTY = 140.0;
	private static final double MAX_FIRE_FIX_AGE_S = 8.0;
	private static final long MIN_SHOT_SPACING_TICKS = 14 * 50; // 14s
	private static final long SALVO_SECOND_DELAY_TICKS = 225; // 4.5s (~103m separation, completely clear of 50m blast!)
	private static final long POST_LAUNCH_CLEAR_TICKS = 18 * 50; // 18s committed FFI clear turn

	private static final double BOUNDARY_MARGIN = 1_300.0;
	private static final double FLOOR_CLEARANCE = 92.0;
	private static final double WAYPOINT_ARRIVAL_M = 280.0;

	private static final long SEARCH_PING_INTERVAL_TICKS = 20 * 50;
	private static final long TRACK_PING_INTERVAL_TICKS = 15 * 50;
	private static final long FIRE_LOCK_PING_INTERVAL_TICKS = 750; // 15s (actual engine cooldown)
	private static final long EVADE_HOLD_TICKS = 18 * 50; // > 15s active sonar cooldown
	private static final long SILENT_WINDOW_TICKS = 4 * 50;

	private static final double MAX_SUB_SPEED_REF = 15.0;

	// ── Per-match state ──────────────────────────────────────────────

	private MatchConfig config;
	private AcousticNav nav;
	private ContactFusion fusion;

	private final List<StrategicWaypoint> objectives = new ArrayList<>();
	private int objectiveIndex;

	private List<Vec3> route = List.of();
	private int routeIndex;
	private Vec3 routeGoal;
	private int patrolIndex;
	private long lastPlanTick = -10_000;

	private long lastPingTick = -10_000;
	private long lastShotTick = -10_000;
	private long lastLaunchClearUntil = -1;
	private double postLaunchClearHeading;
	private int salvoPending;
	private long salvoNextTick = -1;
	private boolean lastPincerLeft;
	private int lastCrankSide = 1;

	private long evadeUntilTick = -1;
	private double evadeHeading;
	private double evadeThreatBearing = Double.NaN;
	private double evadeDepth = -230.0;
	private boolean evadeCommittedJink;
	private boolean evadeTailRunning;
	private int evadeSide; // -1 = port break, +1 = starboard break, 0 = unset
	private long silentPulseEndTick = -1;

	private int lastRecordedHp = 1000;
	private double lastDamageHeading;
	private long lastDamageEvadeUntil = -1;

	private double stuckAnchorX;
	private double stuckAnchorY;
	private long stuckAnchorTick;
	private long shallowEscapeUntilTick = -1;

	public GeminiHelium4Sub() {
	}

	@Override
	public String name() {
		return DISPLAY_NAME;
	}

	@Override
	public String shortName() {
		return SHORT_NAME;
	}

	@Override
	public TorpedoController createTorpedoController() {
		return new HeliumTorpedo();
	}

	@Override
	public void onMatchStart(MatchContext context) {
		this.config = context.config();
		this.nav = new AcousticNav(context.terrain(), config.battleArea(), context.thermalLayers(), config.ratedDepth());
		this.fusion = new ContactFusion(config.maxSubSpeed());
		this.fusion.reset(config.startingHp());

		this.route = List.of();
		this.routeIndex = 0;
		this.routeGoal = null;
		this.patrolIndex = 0;
		this.objectiveIndex = 0;
		this.lastPlanTick = -10_000;

		this.lastPingTick = -10_000;
		this.lastShotTick = -10_000;
		this.lastLaunchClearUntil = -1;
		this.postLaunchClearHeading = 0.0;
		this.salvoPending = 0;
		this.salvoNextTick = -1;
		this.lastPincerLeft = false;
		this.lastCrankSide = 1;

		this.evadeUntilTick = -1;
		this.evadeHeading = 0.0;
		this.evadeThreatBearing = Double.NaN;
		this.evadeDepth = -230.0;
		this.evadeCommittedJink = false;
		this.evadeTailRunning = false;
		this.evadeSide = 0;
		this.silentPulseEndTick = -1;

		this.lastRecordedHp = config.startingHp();
		this.lastDamageEvadeUntil = -1;
		this.stuckAnchorX = 0.0;
		this.stuckAnchorY = 0.0;
		this.stuckAnchorTick = -1;
		this.shallowEscapeUntilTick = -1;
	}

	@Override
	public void setObjectives(List<StrategicWaypoint> mandatoryObjectives) {
		objectives.clear();
		if (mandatoryObjectives != null) {
			objectives.addAll(mandatoryObjectives);
		}
		objectiveIndex = 0;
		route = List.of();
	}

	@Override
	public void onMatchEnd(MatchResult result) {
		// All state resets cleanly in onMatchStart.
	}

	@Override
	public void onTick(SubmarineInput input, SubmarineOutput output) {
		long tick = input.tick();
		Pose pose = input.self().pose();
		Vec3 pos = pose.position();
		int hp = input.self().hp();
		int torpsLeft = input.self().torpedoesRemaining();
		double speed = Math.abs(input.self().surgeSpeed());

		// 1. Update sensor fusion (active/passive contacts, enemy pings, explosions, threats).
		ContactFusion.TorpedoThreat threat = fusion.update(input);
		if (fusion.hasTrack()) {
			output.publishContactEstimate(fusion.toContactEstimate(tick));
		}

		// React only to meaningful unexpected damage (skip tiny <30 HP terrain scrapes!).
		if (hp < lastRecordedHp) {
			int dmg = lastRecordedHp - hp;
			lastRecordedHp = hp;
			if (dmg >= 30) {
				if (threat != null) {
					lastDamageHeading = pickEvadeHeading(pos, pose.heading(), threat.bearing, threat.range, 130.0);
				} else {
					lastDamageHeading = GeoMath.normalizeAngle(pose.heading() + GeoMath.HALF_PI);
				}
				lastDamageEvadeUntil = tick + 12 * 50;
			}
		}

		// 2. Refresh sticky threat evasion state (prevents 1-tick active->passive overwrites!).
		// Physics: torp 23 m/s vs sub 15 m/s -> closing = 8 m/s -> fuel 240s max closure = 1920 m.
		// Running 180° away maximizes time-to-intercept and burns enemy torpedo fuel at ALL non-terminal
		// ranges (including when only a passive bearing is known!); switch to a committed beam break +
		// depth shift only when the torpedo is genuinely terminal.
		if (threat != null && threat.closingFast) {
			// Ping on cooldown during evasion so active range stays continuously fresh (no baffle penalty!).
			if (input.activeSonarCooldownTicks() == 0) {
				output.activeSonarPing();
				lastPingTick = tick;
			}
			double estRange = fusion.estimatedTorpedoRange(tick, threat, evadeTailRunning);
			boolean terminalDanger = (estRange >= 0.0 && estRange < TERMINAL_JINK_RANGE)
					|| (!threat.active && estRange < 0.0 && threat.signalExcess >= 60.0);
			if (terminalDanger) {
				salvoPending = 0;
			}

			double refBearing = threat.active ? threat.bearing
					: (Double.isNaN(fusion.lastActiveTorpBearing(tick)) ? threat.bearing : fusion.lastActiveTorpBearing(tick));
			double dEnemy = fusion.hasTrack()
					? GeoMath.dist2(pos.x(), pos.y(), fusion.targetX(), fusion.targetY())
					: Double.NaN;
			boolean safeForSalvoFollowup = !terminalDanger && salvoPending > 0
					&& (estRange >= 1_200.0 || (estRange < 0.0 && Double.isFinite(dEnemy) && dEnemy > 1_600.0));

			boolean holdingForSalvo = false;
			if (safeForSalvoFollowup && torpsLeft > 0 && fusion.hasTrack()) {
				double tGo = GeoMath.solveInterceptTime(fusion.targetX() - pos.x(), fusion.targetY() - pos.y(),
						fusion.targetVx(), fusion.targetVy(), 22.0, 120.0);
				double lx = fusion.targetX() + fusion.targetVx() * tGo;
				double ly = fusion.targetY() + fusion.targetVy() * tGo;
				double lb = GeoMath.bearingTo(pos.x(), pos.y(), lx, ly);
				if (tick >= salvoNextTick) {
					if (GeoMath.angleDiffAbs(pose.heading(), lb) <= Math.toRadians(100.0)
							&& isLaunchTubeClear(pos, pose.heading(), speed)) {
						launchTorpedo(input, output, lx, ly, lb, pose, speed, true);
					} else if (tick - salvoNextTick > 220) {
						salvoPending = 0;
					} else {
						holdingForSalvo = true;
						evadeHeading = GeoMath.normalizeAngle(lb + lastCrankSide * Math.toRadians(80.0));
					}
				} else if (salvoNextTick - tick <= SALVO_SECOND_DELAY_TICKS) {
					holdingForSalvo = true;
					// Keep cranking away during the 4.5s salvo spacing instead of turning back bow-on!
					evadeHeading = GeoMath.normalizeAngle(lb + lastCrankSide * Math.toRadians(80.0));
				}
			} else if (!terminalDanger) {
				salvoPending = 0;
			}

			evadeThreatBearing = refBearing;
			if (holdingForSalvo) {
				evadeTailRunning = false;
			} else if (!terminalDanger) {
				// Optional quick snap-shot before tail-running if already aligned on a fresh enemy track.
				if (!evadeTailRunning && salvoPending == 0 && torpsLeft > 0 && fusion.hasTrack()
						&& fusion.activeOwnTorpedoes() < 2
						&& tick - lastShotTick >= MIN_SHOT_SPACING_TICKS
						&& fusion.secondsSinceFix(tick) <= 6.0 && fusion.uncertaintyRadius() <= 110.0) {
					if (Double.isFinite(dEnemy) && dEnemy >= MIN_FIRE_RANGE && dEnemy <= MAX_FIRE_RANGE) {
						double tGo = GeoMath.solveInterceptTime(fusion.targetX() - pos.x(), fusion.targetY() - pos.y(),
								fusion.targetVx(), fusion.targetVy(), 22.0, 120.0);
						double lx = fusion.targetX() + fusion.targetVx() * tGo;
						double ly = fusion.targetY() + fusion.targetVy() * tGo;
						double lb = GeoMath.bearingTo(pos.x(), pos.y(), lx, ly);
						if (GeoMath.angleDiffAbs(pose.heading(), lb) <= Math.toRadians(84.0)
								&& isLaunchTubeClear(pos, pose.heading(), speed)) {
							launchTorpedo(input, output, lx, ly, lb, pose, speed, false);
						}
					}
				}
				evadeTailRunning = true;
				evadeCommittedJink = false;
				evadeSide = 0;
				evadeHeading = pickTailRunHeading(pos, pose.heading(), pos.z(), refBearing);
			} else if (!evadeCommittedJink) {
				evadeTailRunning = false;
				evadeCommittedJink = true;
				evadeSide = chooseEvadeSide(pos, pose.heading(), refBearing, estRange, 102.0);
				evadeHeading = GeoMath.normalizeAngle(refBearing + evadeSide * Math.toRadians(102.0));
			}

			evadeUntilTick = tick + EVADE_HOLD_TICKS;
			double threatZ = Double.isFinite(threat.depth) ? threat.depth : pos.z();
			evadeDepth = nav.pickStealthDepth(pos.x(), pos.y(), threatZ, FLOOR_CLEARANCE, hp, config.startingHp());
			if (terminalDanger) {
				double shiftZ = pos.z() < -180.0 ? -95.0 : -290.0;
				evadeDepth = nav.clampOperatingDepth(shiftZ, hp, config.startingHp());
			}
		} else if (tick >= evadeUntilTick) {
			evadeCommittedJink = false;
			evadeTailRunning = false;
			evadeSide = 0;
			evadeThreatBearing = Double.NaN;
		}

		double desiredHeading;
		double desiredDepth;
		double targetSpeed;
		boolean engageClutch = true;
		String status;

		// 3. Mode arbitration: EVADE -> LAUNCH_CLEAR -> ENGAGE -> STALK/TRACK -> SEARCH
		if (tick < evadeUntilTick || tick < lastDamageEvadeUntil) {
			status = "EVADE";
			desiredHeading = tick < evadeUntilTick ? evadeHeading : lastDamageHeading;
			desiredDepth = evadeDepth;
			targetSpeed = config.maxSubSpeed();
		} else if (tick < lastLaunchClearUntil && salvoPending == 0) {
			// Clear the launch lane and show beam aspect (keeps enemy off baffles while reloading!).
			status = "CLEAR";
			desiredHeading = postLaunchClearHeading;
			desiredDepth = nav.pickStealthDepth(pos.x(), pos.y(), fusion.targetZ(), FLOOR_CLEARANCE, hp, config.startingHp());
			// Quiet non-cavitating escape speed while our shot runs.
			double cav = nav.cavitationSpeedAt(pos.z());
			targetSpeed = Math.max(4.5, cav - 0.5);
			// Keep situational picture alive gently while enemy is alive and our shot is finishing.
			if (fusion.hasTrack() && fusion.secondsSinceActiveFix(tick) > 14.0 && torpsLeft > 0) {
				maybePing(input, output, TRACK_PING_INTERVAL_TICKS);
			}
		} else if (fusion.hasTrack() && torpsLeft > 0) {
			double dist = GeoMath.dist2(pos.x(), pos.y(), fusion.targetX(), fusion.targetY());
			double fixAge = fusion.secondsSinceFix(tick);
			double activeAge = fusion.secondsSinceActiveFix(tick);
			double unc = fusion.uncertaintyRadius();
			double brgToTarget = GeoMath.bearingTo(pos.x(), pos.y(), fusion.targetX(), fusion.targetY());

			// Compute predicted intercept bearing for clean bow alignment.
			double tGo = GeoMath.solveInterceptTime(fusion.targetX() - pos.x(), fusion.targetY() - pos.y(),
					fusion.targetVx(), fusion.targetVy(), 22.0, 120.0);
			double leadX = fusion.targetX() + fusion.targetVx() * tGo;
			double leadY = fusion.targetY() + fusion.targetVy() * tGo;
			double leadBearing = GeoMath.bearingTo(pos.x(), pos.y(), leadX, leadY);

			boolean inEnvelope = dist >= MIN_FIRE_RANGE && dist <= MAX_FIRE_RANGE;
			boolean readySalvoSecond = salvoPending > 0 && tick >= salvoNextTick;
			boolean readyPrimary = canLaunchPrimary(input.self().torpedoesRemaining(), tick, dist, fixAge, activeAge, unc);

			if (readySalvoSecond || readyPrimary) {
				status = "ENGAGE";
				// Crank ±68° off the target instead of charging bow-on: keeps target outside rear baffle
				// and cuts 180° counter-fire reversal penalty by ~350–450m!
				int crankSide = chooseCrankSide(pos, pose.heading(), leadBearing, CRANK_ANGLE_DEG);
				lastCrankSide = crankSide;
				desiredHeading = GeoMath.normalizeAngle(leadBearing
						+ crankSide * Math.toRadians(readySalvoSecond ? 78.0 : CRANK_ANGLE_DEG));
				desiredDepth = nav.pickListeningDepth(pos.x(), pos.y(), fusion.targetZ(), FLOOR_CLEARANCE, hp, config.startingHp());
				// Keep moderate non-cavitating speed so torpedo exits fast without +15 dB cavitation.
				targetSpeed = Math.max(4.5, nav.cavitationSpeedAt(pos.z()) - 0.5);

				double alignErr = GeoMath.angleDiffAbs(pose.heading(), leadBearing);
				if (alignErr <= FIRE_ALIGN_RAD && isLaunchTubeClear(pos, pose.heading(), speed)) {
					launchTorpedo(input, output, leadX, leadY, leadBearing, pose, speed, readySalvoSecond);
				}
			} else if (inEnvelope) {
				status = "FIRE_LOCK";
				// Hold ±68° crank while building crisp velocity lock so we're already partly turned away.
				int crankSide = chooseCrankSide(pos, pose.heading(), leadBearing, CRANK_ANGLE_DEG);
				lastCrankSide = crankSide;
				desiredHeading = GeoMath.normalizeAngle(leadBearing + crankSide * Math.toRadians(CRANK_ANGLE_DEG));
				desiredDepth = nav.pickListeningDepth(pos.x(), pos.y(), fusion.targetZ(), FLOOR_CLEARANCE, hp, config.startingHp());
				targetSpeed = Math.max(4.5, nav.cavitationSpeedAt(pos.z()) - 0.6);
				if (activeAge >= FIRE_LOCK_PING_INTERVAL_TICKS / 50.0 || unc > MAX_FIRE_UNCERTAINTY) {
					maybePing(input, output, FIRE_LOCK_PING_INTERVAL_TICKS);
				}
			} else if (dist > MAX_FIRE_RANGE) {
				status = "CLOSE";
				Vec3 wp = navigateTo(tick, pos, new Vec3(fusion.targetX(), fusion.targetY(),
						nav.pickListeningDepth(pos.x(), pos.y(), fusion.targetZ(), FLOOR_CLEARANCE, hp, config.startingHp())),
						Purpose.INTERCEPT, output);
				desiredHeading = GeoMath.bearingTo(pos.x(), pos.y(), wp.x(), wp.y());
				desiredDepth = wp.z();
				double cav = nav.cavitationSpeedAt(pos.z());
				// Stay non-cavitating when stealthily closing, but sprint briskly if far or already pinged!
				boolean enemyAware = tick - fusion.lastEnemyPingTick() < 25 * 50;
				targetSpeed = (dist > 4_400.0 || enemyAware) ? Math.min(config.maxSubSpeed(), cav + 3.5)
						: Math.max(4.5, cav - 0.4);
				if (activeAge > 14.0) {
					maybePing(input, output, TRACK_PING_INTERVAL_TICKS);
				}
			} else {
				// Too close (< MIN_FIRE_RANGE): open gently on beam aspect so we can fire safely.
				status = "STANDOFF";
				desiredHeading = GeoMath.normalizeAngle(brgToTarget + Math.toRadians(115.0));
				desiredDepth = nav.pickStealthDepth(pos.x(), pos.y(), fusion.targetZ(), FLOOR_CLEARANCE, hp, config.startingHp());
				targetSpeed = nav.cavitationSpeedAt(pos.z()) - 0.5;
			}
		} else if (torpsLeft <= 0) {
			// Out of ammo: sprint away from armed threats inside engagement reach to maximize survival,
			// otherwise stay deep & ultra-quiet.
			status = "DISENGAGE";
			if (fusion.hasTrack()) {
				double dEnemy = GeoMath.dist2(pos.x(), pos.y(), fusion.targetX(), fusion.targetY());
				double brgToEnemy = GeoMath.bearingTo(pos.x(), pos.y(), fusion.targetX(), fusion.targetY());
				desiredDepth = nav.pickStealthDepth(pos.x(), pos.y(), fusion.targetZ(), FLOOR_CLEARANCE, hp, config.startingHp());
				if (dEnemy < 5_800.0) {
					desiredHeading = pickTailRunHeading(pos, pose.heading(), pos.z(), brgToEnemy);
					targetSpeed = config.maxSubSpeed();
				} else {
					desiredHeading = GeoMath.normalizeAngle(brgToEnemy + Math.PI);
					targetSpeed = Math.max(4.5, nav.cavitationSpeedAt(pos.z()) - 2.0);
				}
			} else if (!Double.isNaN(fusion.lastPassiveBearing()) && fusion.secondsSincePassive(tick) < 40.0) {
				desiredHeading = pickTailRunHeading(pos, pose.heading(), pos.z(), fusion.lastPassiveBearing());
				desiredDepth = nav.pickStealthDepth(pos.x(), pos.y(), -180.0, FLOOR_CLEARANCE, hp, config.startingHp());
				targetSpeed = config.maxSubSpeed();
			} else {
				Vec3 wp = nextPatrolWaypoint(tick, pos, hp, output);
				desiredHeading = GeoMath.bearingTo(pos.x(), pos.y(), wp.x(), wp.y());
				desiredDepth = wp.z();
				targetSpeed = Math.max(4.5, nav.cavitationSpeedAt(pos.z()) - 2.0);
			}
		} else if (!Double.isNaN(fusion.lastPassiveBearing()) && fusion.secondsSincePassive(tick) < 35.0) {
			status = "TRACK";
			// Angle 28 deg off bearing (subtle TMA leg + clear baffles!) while getting a range-fix ping.
			double b = fusion.lastPassiveBearing();
			double side = ((tick / 1200) % 2 == 0) ? 1.0 : -1.0;
			desiredHeading = GeoMath.normalizeAngle(b + side * Math.toRadians(28.0));
			desiredDepth = nav.pickListeningDepth(pos.x(), pos.y(), -210.0, FLOOR_CLEARANCE, hp, config.startingHp());
			targetSpeed = Math.max(5.0, nav.cavitationSpeedAt(pos.z()) - 1.5);
			maybePing(input, output, TRACK_PING_INTERVAL_TICKS);
		} else {
			status = "SEARCH";
			Vec3 wp = nextPatrolWaypoint(tick, pos, hp, output);
			desiredHeading = GeoMath.bearingTo(pos.x(), pos.y(), wp.x(), wp.y());
			desiredDepth = wp.z();

			// Gentle baffle-clearing weave while cruising deep & quiet.
			double weave = Math.sin(tick * 0.004) * Math.toRadians(16.0);
			if (GeoMath.dist2(pos.x(), pos.y(), wp.x(), wp.y()) > 900.0) {
				desiredHeading = GeoMath.normalizeAngle(desiredHeading + weave);
			}

			// Periodic silent drift-and-listen pulses to maximize passive detection range.
			if (tick % (22 * 50) == 0 && tick > 500) {
				silentPulseEndTick = tick + SILENT_WINDOW_TICKS;
			}
			if (tick < silentPulseEndTick) {
				engageClutch = false;
				targetSpeed = 0.0;
			} else {
				double cav = nav.cavitationSpeedAt(pos.z());
				double quietAge = Math.min(fusion.secondsSinceFix(tick), fusion.secondsSincePassive(tick));
				targetSpeed = quietAge > 180.0 ? Math.min(10.0, cav + 1.5) : Math.max(4.5, cav - 0.6);
			}
			maybePing(input, output, SEARCH_PING_INTERVAL_TICKS);
		}

		// Stuck-pocket detector: never orbit a 900m shallow basin for 90+ minutes!
		if ("SEARCH".equals(status) || "CLOSE".equals(status)) {
			if (stuckAnchorTick < 0 || GeoMath.dist2(pos.x(), pos.y(), stuckAnchorX, stuckAnchorY) > 900.0) {
				stuckAnchorX = pos.x();
				stuckAnchorY = pos.y();
				stuckAnchorTick = tick;
			} else if (tick - stuckAnchorTick > 210 * 50) {
				route = List.of();
				routeIndex = 0;
				routeGoal = null;
				patrolIndex++;
				shallowEscapeUntilTick = tick + 120 * 50;
				stuckAnchorTick = tick;
			}
		} else {
			stuckAnchorTick = -1;
		}

		// 4. All-mode terrain & battle-area safety overrides (check BOTH desired & actual headings!).
		boolean strictEngage = "ENGAGE".equals(status);
		boolean evading = "EVADE".equals(status);
		double shallowCeiling = tick < shallowEscapeUntilTick
				? Math.min(-48.0, desiredDepth + 45.0)
				: Math.min(-72.0, desiredDepth + 35.0);
		double avoidBearing = (evading && salvoPending == 0) ? evadeThreatBearing : Double.NaN;
		desiredHeading = nav.steerSafeHeading(pos.x(), pos.y(), pos.z(), pose.heading(), pose.pitch(), desiredHeading,
				speed, BOUNDARY_MARGIN, shallowCeiling, strictEngage, avoidBearing);
		desiredDepth = nav.safeTargetDepthAhead(pos.x(), pos.y(), pose.heading(), desiredHeading, speed, desiredDepth,
				Math.max(FLOOR_CLEARANCE, input.recommendedTerrainClearance()), hp, config.startingHp());

		// Speed governor & emergency brake ONLY for non-climbable steep cliff walls or diving into seafloor!
		double cliffMargin = evading ? 18.0 : 28.0;
		double cliffReach = evading ? (260.0 + speed * 14.0) : (320.0 + speed * 18.0);
		double cliffDist = nav.cliffDistanceAhead(pos.x(), pos.y(), pos.z(), pose.heading(), pose.pitch(),
				cliffMargin, cliffReach);
		boolean reverseBrake = false;
		if (evading) {
			if (cliffDist < 135.0) {
				if (speed > 4.5) {
					reverseBrake = true;
				}
				targetSpeed = 2.0;
				desiredDepth = Math.max(desiredDepth, Math.min(-44.0, pos.z() + 70.0));
			} else if (cliffDist < 225.0) {
				targetSpeed = Math.min(targetSpeed, 7.5);
			} else if (cliffDist < 320.0) {
				targetSpeed = Math.min(targetSpeed, 12.0);
			}
		} else if (cliffDist < 160.0) {
			if (speed > 3.5) {
				reverseBrake = true;
			}
			targetSpeed = 1.0;
			desiredDepth = Math.max(desiredDepth, Math.min(-42.0, pos.z() + 70.0));
		} else if (cliffDist < 280.0) {
			targetSpeed = Math.min(targetSpeed, 5.0);
		} else if (cliffDist < 400.0) {
			targetSpeed = Math.min(targetSpeed, 9.0);
		}

		// Hard boundary guard: never overshoot or creep across the circular battle area wall.
		double bDistNow = nav.boundaryDistance(pos.x(), pos.y());
		if (bDistNow < 560.0) {
			double toCenter = GeoMath.bearingTo(pos.x(), pos.y(), 0.0, 0.0);
			if (bDistNow < 480.0) {
				desiredHeading = toCenter;
			}
			double outwardDot = Math.sin(pose.heading()) * pos.x() + Math.cos(pose.heading()) * pos.y();
			if (outwardDot > 0.0) {
				if (bDistNow < 380.0) {
					// Hold continuous reverse thrust until actually turned back inward or safely inside!
					reverseBrake = true;
					targetSpeed = 0.0;
				} else {
					targetSpeed = Math.min(targetSpeed, 6.0);
				}
			}
		}

		// Prevent broaching straight out to z=0 during steep climbs.
		if (pos.z() > -54.0) {
			desiredDepth = Math.min(desiredDepth, -62.0);
		}

		double localFloor = Math.max(nav.floorAt(pos.x(), pos.y()),
				nav.floorAt(pos.x() + Math.sin(pose.heading()) * 140.0, pos.y() + Math.cos(pose.heading()) * 140.0));
		double diveHeadroom = pos.z() - localFloor;

		output.setStatus(status);
		steer(pose, speed, input.self().surgeSpeed(), desiredHeading, desiredDepth, diveHeadroom, targetSpeed,
				engageClutch, reverseBrake, output);
	}

	private boolean canLaunchPrimary(int torpsLeft, long tick, double dist, double fixAge, double activeAge,
			double uncertainty) {
		if (salvoPending > 0) {
			return false;
		}
		if (dist < MIN_FIRE_RANGE || dist > MAX_FIRE_RANGE) {
			return false;
		}
		// Reserve last 2 torpedoes for higher-probability shots inside 3100m (stops running dry vs kiting foes!).
		if (torpsLeft <= 2 && dist > 3_100.0) {
			return false;
		}
		if (tick - lastShotTick < MIN_SHOT_SPACING_TICKS) {
			return false;
		}
		if (fixAge > MAX_FIRE_FIX_AGE_S || uncertainty > MAX_FIRE_UNCERTAINTY) {
			return false;
		}
		// Require reasonably fresh active lock (or very tight fused track) so we don't waste torps.
		if (activeAge > 9.5 && uncertainty > 70.0) {
			return false;
		}
		// Don't stack >1 torpedo past 3400m (save ammo for close duels), or >2 inside 3400m.
		if (fusion.activeOwnTorpedoes() >= (dist > SALVO_MAX_RANGE ? 1 : 2)) {
			return false;
		}
		return true;
	}

	private void launchTorpedo(SubmarineInput input, SubmarineOutput output, double leadX, double leadY,
			double leadBearing, Pose pose, double speed, boolean isSalvoSecond) {
		long tick = input.tick();
		Vec3 pos = pose.position();
		double targetZ = nav.clampOperatingDepth(fusion.targetZ(), 1000, 1000);
		double dist = GeoMath.dist2(pos.x(), pos.y(), fusion.targetX(), fusion.targetY());
		double launchHeading = pose.heading();

		// Pre-plan a committed beam-away turn continuing the crank side (keeps enemy off baffles!).
		int crankSide = chooseCrankSide(pos, launchHeading, leadBearing, 124.0);
		lastCrankSide = crankSide;
		double clearHeading = GeoMath.normalizeAngle(leadBearing + crankSide * Math.toRadians(124.0));
		double evadeSpeed = Math.max(6.5, nav.cavitationSpeedAt(pos.z()) - 0.5);

		// Keep torpedo quiet only until safely clear of launch area (5s), then ping continuously
		// because high-speed torpedo is already passively audible in open water; continuous lock
		// prevents missing evasive turns during long sprints!
		double silentUntil = 9_999.0;

		// Slight lateral pincer offset on 2-torpedo salvos to trap turning targets.
		double lateralBias = 0.0;
		int torpsRemaining = input.self().torpedoesRemaining();
		if (isSalvoSecond) {
			lateralBias = lastPincerLeft ? -110.0 : 110.0;
			salvoPending = 0;
		} else if (torpsRemaining >= 4 && dist >= SALVO_MIN_RANGE && dist <= SALVO_MAX_RANGE
				&& fusion.estimatedEnemyHp() > 400 && fusion.activeOwnTorpedoes() == 0) {
			lastPincerLeft = !lastPincerLeft;
			lateralBias = lastPincerLeft ? 110.0 : -110.0;
			salvoPending = 1;
			salvoNextTick = tick + SALVO_SECOND_DELAY_TICKS;
		}

		// Compute up to 3 compact A* waypoints for terrain-hugging / island-bypassing transit.
		List<Vec3> twps = nav.planTorpedoWaypoints(pos.x(), pos.y(), leadX, leadY, targetZ, 3);
		List<double[]> compact = new ArrayList<>(twps.size());
		for (Vec3 w : twps) {
			compact.add(new double[]{w.x(), w.y()});
		}

		// Mixed proximity fuses: 5.0m #1 delivers 972 dmg (leaves 28 HP!), 13.5m #2 gives 2.7x
		// easier catch radius (639 dmg) to finish or catch dodgers, and 15.5m finishes <=550 HP foes.
		double fuseRadius;
		if (fusion.estimatedEnemyHp() <= 550) {
			fuseRadius = FINISHER_FUSE_RADIUS;
		} else if (isSalvoSecond) {
			fuseRadius = SALVO_SECOND_FUSE_RADIUS;
		} else {
			fuseRadius = DEFAULT_FUSE_RADIUS;
		}

		double svx = Math.sin(pose.heading()) * speed;
		double svy = Math.cos(pose.heading()) * speed;
		TorpedoMission mission = new TorpedoMission(
				fusion.targetX(), fusion.targetY(), targetZ, fusion.targetVx(), fusion.targetVy(),
				pos.x(), pos.y(), pos.z(), svx, svy,
				clearHeading, evadeSpeed, tick,
				silentUntil, fuseRadius, lateralBias, compact);

		output.publishFiringSolution(new FiringSolution(fusion.targetX(), fusion.targetY(),
				fusion.targetHeading(), fusion.targetSpeed(), fusion.solutionQuality(tick)));
		output.launchTorpedo(new TorpedoLaunchCommand(launchHeading, 0.0, fuseRadius, mission.encode()));

		fusion.registerOwnLaunch(tick, pos.x(), pos.y(), launchHeading, speed,
				fusion.targetX(), fusion.targetY(), fusion.targetVx(), fusion.targetVy());
		lastShotTick = tick;
		if (salvoPending == 0) {
			postLaunchClearHeading = clearHeading;
			lastLaunchClearUntil = tick + POST_LAUNCH_CLEAR_TICKS;
		}
	}

	private int chooseCrankSide(Vec3 pos, double currentHeading, double leadBearing, double crankDeg) {
		double off = Math.toRadians(crankDeg);
		double left = GeoMath.normalizeAngle(leadBearing - off);
		double right = GeoMath.normalizeAngle(leadBearing + off);
		double leftSpace = nav.boundaryDistance(pos.x() + Math.sin(left) * 1_100.0, pos.y() + Math.cos(left) * 1_100.0);
		double rightSpace = nav.boundaryDistance(pos.x() + Math.sin(right) * 1_100.0, pos.y() + Math.cos(right) * 1_100.0);
		double leftFloor = nav.floorAt(pos.x() + Math.sin(left) * 700.0, pos.y() + Math.cos(left) * 700.0);
		double rightFloor = nav.floorAt(pos.x() + Math.sin(right) * 700.0, pos.y() + Math.cos(right) * 700.0);
		double scoreL = Math.min(leftSpace, 2_200.0) * 0.8 - Math.max(0.0, leftFloor + 140.0) * 8.0
				- GeoMath.angleDiffAbs(currentHeading, left) * 450.0;
		double scoreR = Math.min(rightSpace, 2_200.0) * 0.8 - Math.max(0.0, rightFloor + 140.0) * 8.0
				- GeoMath.angleDiffAbs(currentHeading, right) * 450.0;
		return scoreL >= scoreR ? -1 : 1;
	}

	private double pickTailRunHeading(Vec3 pos, double currentHeading, double currentZ, double threatBearing) {
		// Scan deep-water escape rays across 180° ± 58° so we hold full 15 m/s without braking
		// into shoals, islands, or the arena boundary, while maximizing radial escape speed.
		double away = GeoMath.normalizeAngle(threatBearing + Math.PI);
		double[] offsetsDeg = {0, 15, -15, 30, -30, 45, -45, 58, -58};
		double bestHdg = away;
		double bestScore = Double.NEGATIVE_INFINITY;
		for (double offDeg : offsetsDeg) {
			double cand = GeoMath.normalizeAngle(away + Math.toRadians(offDeg));
			double rayScore = nav.scoreEscapeRay(pos.x(), pos.y(), currentZ, cand, 1_850.0);
			// Strongly reward pure radial escape (cos(offDeg) * 15 m/s!) plus slight turn continuity.
			double radialBonus = Math.cos(Math.toRadians(offDeg)) * 2_400.0;
			double turnCost = GeoMath.angleDiffAbs(currentHeading, cand) * 180.0;
			double score = rayScore + radialBonus - turnCost;
			if (score > bestScore) {
				bestScore = score;
				bestHdg = cand;
			}
		}
		return bestHdg;
	}

	private int chooseEvadeSide(Vec3 pos, double currentHeading, double threatBearing, double threatRange,
			double offAngleDeg) {
		double off = Math.toRadians(offAngleDeg);
		double left = GeoMath.normalizeAngle(threatBearing - off);
		double right = GeoMath.normalizeAngle(threatBearing + off);
		double scoreL = scoreEvadeOption(pos, currentHeading, threatBearing, threatRange, left);
		double scoreR = scoreEvadeOption(pos, currentHeading, threatBearing, threatRange, right);
		return scoreL >= scoreR ? -1 : 1;
	}

	private double pickEvadeHeading(Vec3 pos, double currentHeading, double threatBearing, double threatRange,
			double offAngleDeg) {
		int side = chooseEvadeSide(pos, currentHeading, threatBearing, threatRange, offAngleDeg);
		return GeoMath.normalizeAngle(threatBearing + side * Math.toRadians(offAngleDeg));
	}

	private double scoreEvadeOption(Vec3 pos, double currentHeading, double threatBearing, double threatRange, double cand) {
		double px = pos.x() + Math.sin(cand) * 650.0;
		double py = pos.y() + Math.cos(cand) * 650.0;
		double bDist = nav.boundaryDistance(px, py);
		double floor = nav.floorAt(px, py);
		double turnCost = GeoMath.angleDiffAbs(currentHeading, cand) * 260.0;

		double ridgeBonus = 0.0;
		if (threatRange > 150.0) {
			double tx = pos.x() + Math.sin(threatBearing) * Math.min(threatRange, 1_500.0);
			double ty = pos.y() + Math.cos(threatBearing) * Math.min(threatRange, 1_500.0);
			double occ = nav.estimateTerrainOcclusionDb(px, py, pos.z(), tx, ty, pos.z(), 80.0);
			ridgeBonus = Math.min(occ, 60.0) * 14.0;
		}
		double shallowPenalty = floor > -95.0 ? (floor + 95.0) * 25.0 : 0.0;
		double wallPenalty = bDist < 850.0 ? (850.0 - bDist) * 1.8 : 0.0;
		return bDist * 0.6 + ridgeBonus - turnCost - shallowPenalty - wallPenalty;
	}

	private void maybePing(SubmarineInput input, SubmarineOutput output, long minIntervalTicks) {
		if (input.activeSonarCooldownTicks() == 0 && input.tick() - lastPingTick >= minIntervalTicks) {
			output.activeSonarPing();
			lastPingTick = input.tick();
		}
	}

	private Vec3 navigateTo(long tick, Vec3 pos, Vec3 goal, Purpose purpose, SubmarineOutput output) {
		boolean needReplan = routeIndex >= route.size()
				|| routeGoal == null
				|| GeoMath.dist2(routeGoal.x(), routeGoal.y(), goal.x(), goal.y()) > 450.0
				|| (tick - lastPlanTick > 10 * 50 && purpose == Purpose.INTERCEPT);
		if (needReplan && tick - lastPlanTick > 100) {
			route = nav.planSubRoute(pos.x(), pos.y(), goal.x(), goal.y(), goal.z());
			routeIndex = 0;
			routeGoal = goal;
			lastPlanTick = tick;
		}
		while (routeIndex < route.size()
				&& GeoMath.dist2(pos.x(), pos.y(), route.get(routeIndex).x(), route.get(routeIndex).y()) < WAYPOINT_ARRIVAL_M) {
			routeIndex++;
		}
		Vec3 next = routeIndex < route.size() ? route.get(routeIndex) : goal;
		publishRoute(output, purpose);
		return next;
	}

	private Vec3 nextPatrolWaypoint(long tick, Vec3 pos, int hp, SubmarineOutput output) {
		if (objectiveIndex < objectives.size()) {
			StrategicWaypoint obj = objectives.get(objectiveIndex);
			if (GeoMath.dist2(pos.x(), pos.y(), obj.x(), obj.y()) < obj.arrivalRadius() + 100.0) {
				objectiveIndex++;
				route = List.of();
			} else {
				return navigateTo(tick, pos,
						new Vec3(obj.x(), obj.y(), nav.clampOperatingDepth(obj.preferredDepth(), hp, config.startingHp())),
						obj.purpose(), output);
			}
		}

		// Sweep inner + outer sectors covering the full 7000m arena so corner-camping enemies are found.
		if (routeIndex >= route.size()) {
			double r = Math.max(2_200.0, nav.areaExtent() * 0.68);
			double[][] pts = {
					{r * 0.52, r * 0.52},
					{-r * 0.60, r * 0.55},
					{0.0, 0.0},
					{r * 0.72, -r * 0.45},
					{-r * 0.68, -r * 0.50},
					{0.0, r * 0.78},
					{r * 0.78, 0.0},
					{0.0, -r * 0.76},
					{-r * 0.78, 0.0}
			};
			double[] target = pts[patrolIndex++ % pts.length];
			double z = nav.pickStealthDepth(target[0], target[1], -180.0, FLOOR_CLEARANCE, hp, config.startingHp());
			route = nav.planSubRoute(pos.x(), pos.y(), target[0], target[1], z);
			routeIndex = 0;
			routeGoal = new Vec3(target[0], target[1], z);
			lastPlanTick = tick;
		}
		while (routeIndex < route.size()
				&& GeoMath.dist2(pos.x(), pos.y(), route.get(routeIndex).x(), route.get(routeIndex).y()) < WAYPOINT_ARRIVAL_M) {
			routeIndex++;
		}
		Vec3 next = routeIndex < route.size() ? route.get(routeIndex) : (routeGoal != null ? routeGoal : new Vec3(0, 0, -210));
		publishRoute(output, Purpose.PATROL);
		return next;
	}

	private void publishRoute(SubmarineOutput output, Purpose purpose) {
		for (int i = routeIndex; i < route.size(); i++) {
			Vec3 wp = route.get(i);
			output.publishWaypoint(new Waypoint(wp.x(), wp.y(), wp.z(), i == routeIndex));
		}
		if (!route.isEmpty()) {
			Vec3 g = route.getLast();
			output.publishStrategicWaypoint(new Waypoint(g.x(), g.y(), g.z(), true), purpose);
		}
	}

	private boolean isLaunchTubeClear(Vec3 pos, double heading, double speed) {
		if (speed < 2.8) {
			return false;
		}
		double obstacleFloorLimit = Math.min(-28.0, pos.z() + 20.0);
		return nav.isSegmentClear(pos.x(), pos.y(),
				pos.x() + Math.sin(heading) * 145.0, pos.y() + Math.cos(heading) * 145.0,
				obstacleFloorLimit, 30.0);
	}

	private static void steer(Pose pose, double currentSpeed, double signedSpeed, double desiredHeading,
			double desiredDepth, double diveHeadroom, double targetSpeed, boolean engageClutch, boolean reverseBrake,
			SubmarineOutput output) {
		double headingErr = GeoMath.shortestAngleDelta(pose.heading(), desiredHeading);
		double rudder = GeoMath.clamp(headingErr / Math.toRadians(28.0), -1.0, 1.0);
		if (reverseBrake && signedSpeed < -0.25) {
			rudder = -rudder;
		}

		double depthErr = desiredDepth - pose.position().z();
		double maxPitch = Math.abs(depthErr) > 65.0 ? Math.toRadians(22.0) : Math.toRadians(16.0);
		// Strong upward pitch damping near the surface so fast climbs never breach to z=0.
		if (depthErr > 0.0 && pose.position().z() > -95.0) {
			maxPitch = pose.position().z() > -62.0 ? Math.toRadians(5.0) : Math.toRadians(10.0);
		}
		// Dive pitch damping when floor headroom is tight so 15 m/s subs never nose-dive into shelves.
		if (depthErr < 0.0 && diveHeadroom < 190.0) {
			if (diveHeadroom < 100.0) {
				maxPitch = Math.toRadians(5.0);
			} else if (diveHeadroom < 145.0) {
				maxPitch = Math.toRadians(10.0);
			} else {
				maxPitch = Math.toRadians(14.0);
			}
		}
		double targetPitch = GeoMath.clamp(depthErr / 110.0, -maxPitch, maxPitch);
		double pitchErr = targetPitch - pose.pitch();
		double sternPlanes = GeoMath.clamp(pitchErr / Math.toRadians(11.0), -1.0, 1.0);

		double throttle;
		if (reverseBrake) {
			throttle = -0.85;
			engageClutch = true;
		} else if (!engageClutch) {
			throttle = 0.0;
		} else {
			// Quadratic drag model: steady-state throttle ≈ (v / v_max)^2, with gentle proportional trim.
			double vFrac = GeoMath.clamp(targetSpeed / MAX_SUB_SPEED_REF, 0.0, 1.0);
			double ff = vFrac * vFrac;
			double speedErr = targetSpeed - currentSpeed;
			throttle = GeoMath.clamp(ff + speedErr * 0.14, 0.0, 1.0);
		}

		output.setEngineClutch(engageClutch);
		output.setThrottle(throttle);
		output.setRudder(rudder);
		output.setSternPlanes(sternPlanes);
		output.setBallast(0.5);
	}
}
