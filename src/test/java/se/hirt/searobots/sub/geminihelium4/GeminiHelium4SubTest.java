package se.hirt.searobots.sub.geminihelium4;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import se.hirt.searobots.api.MatchConfig;
import se.hirt.searobots.api.SubmarineController;
import se.hirt.searobots.api.VehicleConfig;
import se.hirt.searobots.engine.SimulationListener;
import se.hirt.searobots.engine.SimulationLoop;
import se.hirt.searobots.engine.SimulationLoop.ControllerLimits;
import se.hirt.searobots.engine.SubmarineSnapshot;
import se.hirt.searobots.engine.TorpedoSnapshot;
import se.hirt.searobots.engine.WorldGenerator;
import se.hirt.searobots.engine.ships.DefaultAttackSub;

import javax.tools.JavaCompiler;
import javax.tools.ToolProvider;
import java.io.ByteArrayOutputStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;

class GeminiHelium4SubTest {

	@Test
	void compilesStandaloneWithOnlySeaRobotsApi() throws Exception {
		JavaCompiler compiler = ToolProvider.getSystemJavaCompiler();
		assertNotNull(compiler, "Tests must run on a JDK");

		Path apiLocation = Path.of(SubmarineController.class.getProtectionDomain().getCodeSource().getLocation().toURI());
		Path sourceRoot = Path.of("src", "main", "java");
		List<String> sources;
		try (var stream = Files.walk(sourceRoot)) {
			sources = stream.filter(p -> p.toString().endsWith(".java")).map(Path::toString).toList();
		}
		assertFalse(sources.isEmpty());

		Path outDir = Files.createTempDirectory("searobots-hl-javac");
		var args = new ArrayList<String>();
		args.add("--release");
		args.add("25");
		args.add("-proc:none");
		args.add("-cp");
		args.add(apiLocation.toString());
		args.add("-d");
		args.add(outDir.toString());
		args.addAll(sources);

		var err = new ByteArrayOutputStream();
		int exitCode = compiler.run(null, null, err, args.toArray(String[]::new));
		assertEquals(0, exitCode, "Standalone javac failed:\n" + err.toString(StandardCharsets.UTF_8));
	}

	@Test
	void torpedoMissionRoundTrips() {
		var original = new TorpedoMission(1200.5, -800.3, -210.0, 4.2, -3.1,
				-400.0, 200.0, -195.0, 1.5, 2.5, 1.2345, 7.0, 12345L,
				1500.0, 5.5, 110.0, List.of(new double[]{100.0, -50.0}, new double[]{600.0, -400.0}));
		var decoded = TorpedoMission.decode(original.encode());
		assertNotNull(decoded);
		assertEquals(original.targetX, decoded.targetX, 0.2);
		assertEquals(original.targetY, decoded.targetY, 0.2);
		assertEquals(original.launchTick, decoded.launchTick);
		assertEquals(2, decoded.waypoints.size());
	}

	@Test
	void survivesSoloPatrolAndBeatsDefault() {
		long seed = 0x2cL;
		var config = MatchConfig.withDefaults(seed).withMatchDurationTicks(5 * 60 * 50);
		var world = new WorldGenerator().generate(config);

		var sim = new SimulationLoop();
		sim.setSpeedMultiplier(1e9);
		sim.setControllerLimits(ControllerLimits.leagueDefaults());

		var survived = new AtomicBoolean(true);
		var finalHp = new AtomicInteger();

		sim.run(world, List.of(new GeminiHelium4Sub()), List.of(VehicleConfig.submarine()), new SimulationListener() {
			@Override
			public void onTick(long tick, List<SubmarineSnapshot> subs, List<TorpedoSnapshot> torps) {
				var self = subs.getFirst();
				finalHp.set(self.hp());
				if (self.hp() <= 0 || self.forfeited()) {
					survived.set(false);
					sim.stop();
				}
			}

			@Override
			public void onMatchEnd() {
			}
		});

		assertEquals("", sim.forfeitReason(0));
		assertTrue(survived.get(), "Submarine should survive solo patrol (final HP=" + finalHp.get() + ")");

		var combatConfig = MatchConfig.withDefaults(0x13L).withMatchDurationTicks(15 * 60 * 50);
		var combatWorld = new WorldGenerator().generate(combatConfig);
		var combatSim = new SimulationLoop();
		combatSim.setSpeedMultiplier(1e9);
		combatSim.setControllerLimits(ControllerLimits.leagueDefaults());
		var frames = new AtomicInteger();
		combatSim.run(combatWorld, List.of(new GeminiHelium4Sub(), new DefaultAttackSub()),
				List.of(VehicleConfig.submarine(), VehicleConfig.submarine()), new SimulationListener() {
					@Override
					public void onTick(long tick, List<SubmarineSnapshot> subs, List<TorpedoSnapshot> torps) {
						frames.incrementAndGet();
					}

					@Override
					public void onMatchEnd() {
					}
				});
		assertEquals("", combatSim.forfeitReason(0));
		assertTrue(frames.get() > 100);
	}
}
