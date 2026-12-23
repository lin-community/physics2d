# physics2d

Pure-Lin deterministic 2D physics engine: fixed-step stepping, spatial hash broadphase, convex narrowphase, and a no-GC Sequential Impulse solver.

## Features

- **Deterministic fixed-step stepping**: `World2d.Step(dtMs)` accepts caller-injected milliseconds (no clock, RNG, or global state), accumulates time, and runs at most `maxSubSteps` fixed `fixedDtMs` substeps. Identical initial state and call sequence produce bit-identical state.
- **O(N) spatial hash broadphase**: a reusable flat open-addressed cell table with reusable bucket lists and canonical `(minId, maxId)` pair deduplication. Oversized shapes (such as static floors or walls spanning many cells) are routed to a dedicated list instead of exploding the cell table. Never performs an O(N²) full pair scan for regular bodies.
- **Exact convex narrowphase (`@NoGC`)**: Circle–Circle, AABB–AABB, Circle–AABB (including center-inside-box face resolution), Circle–Convex-Polygon (closest boundary point and containment), and Convex–Convex SAT (Polygon/Polygon, AABB/Polygon). Every contact normal is finite, unit length, and points from body A to body B; coincident centers use the deterministic fallback normal `(1, 0)` and never divide by zero.
- **Sequential Impulse solver (`@NoGC`)**: accumulated normal impulses, clamped Coulomb friction impulses, restitution with a velocity threshold, linear damping, and Baumgarte positional correction with penetration slop and a dt-scaled factor. All solver buffers are caller-owned and reused.
- **Strict validation and structured errors**: `PhysicsErrorKind { DuplicateBody, InvalidBody, InvalidConfig, LimitExceeded }`; validates finite positions/velocities, positive extents, dynamic mass, restitution/friction ranges, strictly convex CCW polygons within `maxPolygonVerts`, and `maxBodies` limits.
- **Zero `unsafe`, zero external bindings**: pure Lin plus `lin-community/vecmath` for vector/AABB math.

## Installation

```toml
[dependencies]
"lin-community/vecmath" = ">=0.1.5"
"lin-community/physics2d" = "0.1.0"
```

Requires Lin `>=0.20.0`.

```bash
lin fetch .
```

## Quick start

```lin
import vecmath
import physics2d

pub fun Main() -> I64 {
	let opts = PhysicsOptions{
		gravity: vecmath.Vec2.New(0.0, -9.81)
		fixedDtMs: 16.6667
		maxSubSteps: 4
		solverIterations: 6
		cellSize: 2.0
		linearDamping: 0.0
	}
	let world = match World2d.New(opts) {
		.Ok(w) => w
		.Err(e) => {
			Println(e.ToString())
			return 1
		}
	}
	// Static floor with rest top at y = 0.
	let floor = Body{
		entity: 1
		pos: vecmath.Vec2.New(0.0, -1.0)
		vel: vecmath.Vec2.Zero()
		shape: .Aabb{ halfX: 20.0; halfY: 1.0 }
		mass: 0.0
		restitution: 0.1
		friction: 0.5
		isStatic: true
	}
	match world.AddBody(floor) {
		.Ok(_) => {}
		.Err(e) => {
			Println(e.ToString())
			return 1
		}
	}
	// Dynamic circle dropped above the floor.
	let ball = Body{
		entity: 2
		pos: vecmath.Vec2.New(0.0, 3.0)
		vel: vecmath.Vec2.Zero()
		shape: .Circle{ radius: 0.5 }
		mass: 1.0
		restitution: 0.5
		friction: 0.3
	}
	match world.AddBody(ball) {
		.Ok(_) => {}
		.Err(e) => {
			Println(e.ToString())
			return 1
		}
	}
	var frame = 0
	for frame < 120 {
		match world.Step(16.6667) {
			.Ok(_) => {}
			.Err(e) => {
				Println(e.ToString())
				return 1
			}
		}
		frame += 1
	}
	match world.Body(2) {
		.Some(b) => Println("ball y = " + b.pos.y.ToString())
		.None => {}
	}
	0
}
```

## API overview

- Types: `PhysicsLimits`, `PhysicsOptions`, `Shape` (`Circle`, `Aabb`, `Polygon`), `Body`, `Contact`, `PhysicsErrorKind`, `PhysicsError`.
- World: `World2d.New(opts)`, `AddBody(body)`, `RemoveBody(entity) -> Bool`, `Body(entity) -> ?Body`, `SetBody(body)`, `Step(dtMs)`, `BodyCount()`, `ContactCount()`, `Contacts()`, `AccumulatorMs()`, `Clear()`.
- Broadphase: `SpatialHash.New(cellSize)`, `FindPairs(bodies)`, `FindPairsPacked(poses, shapes)`, `Pairs()`, `PairCount()`, `OversizedCount()`, `TouchedCellCount()`, `Clear()`.
- Narrowphase: `Collide(pa, sa, pb, sb) -> Collision`, `ShapeAabb(pos, shape) -> Aabb2`.
- Solver: `SolveContacts(poses, vels, invMasses, restitutions, frictions, contactA, contactB, contactNx, contactNy, contactPen, normalImpulses, tangentImpulses, velocityBias, contactMu, iterations, dt)`.

Material mixing is deterministic: contact restitution uses `max(eA, eB)` and friction uses `sqrt(muA * muB)`. A contact is emitted only for strictly positive penetration; touching edges at exactly zero overlap are not contacts. `Step(dtMs)` validates `dtMs` finite and `>= 0`, executes fixed substeps of `fixedDtMs`, and discards accumulated backlog beyond `maxSubSteps`.

## Performance Baselines

Measured with isolated Lin `0.20.2` on `aarch64-macos` (`LIN_HOME=lin/.lin/toolchains/0.20.2`):

```bash
$LIN bench . --samples 5 --time 200ms
```

| Benchmark | Median | allocs/op | Notes |
| :--- | ---: | ---: | :--- |
| `BenchStep500Bodies` | 2.6 ms | 1 | 500 mixed Circle/AABB bodies in a static arena, one `Step(16.6667)` |
| `BenchBroadphase1000Bodies` | 1.8 ms | 0 | 1,000 mixed bodies, `cellSize = 4.0`, reused spatial hash |
| `BenchOverlapPolygonSat` | 15.8 µs | 0 | 6-gon vs 8-gon convex SAT overlap |
| `BenchSolver200Contacts` | 274.6 µs | 0 | 200 contacts × 6 sequential impulse iterations + position correction |

All four benchmarks consume results through `b.Keep(...)`; `BenchStep500Bodies` and `BenchBroadphase1000Bodies` keep a live world/scene across iterations rather than caching fixed answers.

Note: `BenchStep500Bodies` is above the soft `< 1.5 ms` reference target on this host. Profiling attributes the cost to per-contact scalar solver list accesses in Lin `0.20.2` over ~1,000 settled contacts plus broadphase cell bookkeeping; the broadphase remains expected linear, solver/narrowphase allocate 0 bytes in steady state, and no validation or correctness checks are bypassed for benchmarks.

## Testing

```bash
$LIN fmt --check .
$LIN check --deny-warnings .
$LIN test --no-cache .
$LIN test --no-cache --race .
$LIN bench . --samples 5 --time 200ms
```

Coverage includes:

- **Layer 1**: all five shape-pair families plus AABB/Polygon SAT and reverse normal directions, analytic free-fall position/velocity (`error < 1e-9`), linear damping closed form, fixed-step accumulator scheduling, restitution `0.5`/`1.0` bounce velocity, Coulomb friction stopping a sliding box, static-body immovability, contact entity IDs/normals, and body lifecycle.
- **Layer 2 (adversarial)**: duplicate entity IDs, invalid masses/extents/restitutions/frictions/positions/velocities, degenerate/clockwise/collinear/duplicate-vertex/NaN polygons, `maxPolygonVerts` and `maxBodies` boundaries (`limit` passes, `limit + 1` rejected), invalid options and `Step` timesteps, and coincident-circle zero-distance fallback without NaN/Inf.
- **Layer 3 (differential + stress + race)**: 200 deterministic random mixed bodies compared against an O(N²) brute-force AABB pair reference across cell sizes `1.0`, `4.0`, `100.0` (exact pair set and order deterministic, oversized dedupe verified); 1,000 dynamic Circle/AABB bodies plus static floor/side walls simulated for 600 fixed steps, asserting zero NaN/Inf, bounded positions, unit-length contact normals, and bit-identical results across two independent worlds at frames 100/300/600; 4 concurrent coroutines each stepping independent worlds under `--race`.

## Known Limitations

- Translation-only rigid bodies: no rotation, angular velocity, or rotational inertia.
- No joint constraints (hinge/distance/slider) and no continuous collision detection (CCD); very fast or extremely thin bodies can tunnel.
- Polygons must be strictly convex and counter-clockwise in body-local coordinates; concave or clockwise polygons are rejected as `InvalidBody`.
- Each shape pair generates a single contact point (no manifold clipping); tall stacks under heavy load can show Baumgarte slop/compression with the default 6 solver iterations.
- Broadphase cell size is a caller tuning parameter; a cell much larger than typical bodies increases bucket fan-out, while a very wide shape is handled through the oversized list.

## License

Apache-2.0
