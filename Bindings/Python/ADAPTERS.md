# Adding a kernel adapter to mechfaber_cad_kernel

faber talks to a B-rep kernel only through the mechfaber_cad_kernel SPI (`src/mechfaber_cad_kernel/spi.py`, the `Kernel` Protocol).
An adapter is a Python class that implements that Protocol for one kernel. This note is the checklist.

## Layout

```
cadkernel/adapters/<id>/
  pyproject.toml                    # distribution "mechfaber-cad-<id>", entry point below
  src/mechfaber_cad_<id>/__init__.py    # exports Kernel
  src/mechfaber_cad_<id>/kernel.py      # the adapter class
```

`solidcore` (`adapters/solidcore`) is the reference: copy its shape.

## Registering

1. Entry point (installed distributions):

   ```toml
   [project.entry-points."mechfaber_cad_kernel.adapters"]
   occt = "mechfaber_cad_occt:Kernel"
   ```

2. In a source checkout, add the id to `BUILTIN` in `src/mechfaber_cad_kernel/registry.py` (`"occt": "mechfaber_cad_occt:Kernel"`);
   the registry puts `adapters/<id>/src` on `sys.path` when the module is not installed. The `occt`
   line is already there, commented out.

3. Select it with `MECHFABER_CAD_KERNEL=<id>` (environment), `mechfaber_cad_kernel.get_kernel("<id>")`, or `mechfaber_cad_engine.use_kernel("<id>")`
   in-process (tests). `mechfaber_cad_kernel.register(id, factory)` registers one programmatically.

The registry calls the class with no arguments, once per process, and refuses an adapter whose `spi_version`
major differs from `mechfaber_cad_kernel.SPI_VERSION`.

## What the class must provide

- Identity: `id`, `version` (adapter and kernel version: it keys caches and tags native bytes), `spi_version`,
  `resolution` (linear modelling tolerance in mm), `capabilities` (a frozenset of `mechfaber_cad_kernel.Cap`), `stats`
  (a `mechfaber_cad_kernel.Stats`), `has(cap)`.
- Every operation in `mechfaber_cad_kernel.spi_methods()`. An operation behind a capability you do not claim raises
  `mechfaber_cad_kernel.errors.unsupported(self.id, "<op>")`; faber falls back where it has an alternative and otherwise
  reports `GeometryRefused("Unsupported", ...)`.

The contract (module docstring of `spi.py`):

- Units mm, angles in radians (except parameters named `_deg`), right-handed, 4x4 row-vector matrices
  (`p' = p . A + t`). Convert at the boundary if your kernel works in other units.
- Shapes are opaque and immutable. Return a new handle from every operation; never change an input.
- Indices are those of `topology(shape)` of the same shape. Report the topology as the neutral types in
  `types.py` (`Topology`, `FaceInfo`, `EdgeInfo`, surfaces and curves). Report analytic kinds (plane, cylinder,
  circle...) whenever the kernel knows them; faber recognises splines that are really planes, cylinders or
  circles itself.
- Every result is valid or refused. Raise `mechfaber_cad_kernel.KernelError(code, message, kernel_code=..., kernel_id=...)`
  with a neutral code from `errors.py` (`Empty`, `TooLarge`, `NotSolid`, `InvalidInput`, `Failed`,
  `Unsupported`, `ImportFailed`, `Internal`). Map your kernel's codes once, in one table (see
  `mechfaber_cad_solidcore/kernel.py`, `_EXACT` and `neutral_code`).
- Retries, fuzzy values, healing and seam handling stay inside the adapter (solidcore's are in
  `mechfaber_cad_solidcore/boolean.py`).
- `boolean(op, a, b, mode=...)`: `"raw"` one kernel boolean; `"strict"` refused with `NotSolid` unless the result
  is sound; `"robust"` your best pipeline (faber's default). An adapter may return a deferred shape from
  `"robust"` (solidcore does, for results that touch themselves); then `is_deferred` is true for it and `settle`
  resolves it. Adapters without deferral return plain shapes and `settle` is the identity.
- Fillets and chamfers round exactly the edges given (no propagation: faber grows tangent chains itself).
  Chamfer corners are facets. Shell and offset take the join explicitly (`arc` True = rounded).
- Native bytes are tagged: `native_encode` returns `NativeBytes(id, version, payload)`; `native_decode` refuses
  another kernel's tag with `ImportFailed` and may accept your own untagged files.
- A Kernel instance is used from one thread; faber's batch uses processes.

## Proving it

```
MECHFABER_CAD_KERNEL=<id> python -m pytest cadkernel/src/mechfaber_cad_kernel/conformance -q     # T0: 100% of claimed capabilities
MECHFABER_CAD_KERNEL=<id> python -m pytest python/tests/... -q                         # T1, see HANDOFF.md for the list
MECHFABER_CAD_KERNEL=<id> python evals/grade.py                                        # T2 (and the freehand/features suites)
MECHFABER_CAD_KERNEL=<id> python tools/names_golden.py check                           # T4: names, counts, volumes
```

Differences that are expected between kernels (seam edges, face splits)
go in a reviewed manifest, not in the code. Type-check the class against the Protocol with mypy
(`k: mechfaber_cad_kernel.Kernel = MyKernel()`).

## Notes for the planned adapters

- **OCCT** (step 10): pure Python over OCP. `merge_faces` via `ShapeUpgrade_UnifySameDomain`; drive blends edge by
  edge (OCCT grows spines itself); XCAF for `write_step`/`read_step`; fuzzy booleans for coplanar cutters
  (`SetFuzzyValue`); seam edges are reported with `EdgeInfo.seam`.
