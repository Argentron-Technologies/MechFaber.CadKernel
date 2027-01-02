<img src="https://raw.githubusercontent.com/Argentron-Technologies/MechFaber.CadKernel/main/docs/icon.png" width="96" alt="MechFaber">

# mechfaber-cad-solidcore

The [solidcore](https://github.com/Argentron-Technologies/solidcore) CAD kernel for Python, as one finished module: no
compiler needed. It is the kernel `mechfaber-build123d` runs on, and you normally install it with that:

```sh
pip install "mechfaber-build123d[solidcore]"
```

```python
from build123d import *

plate = fillet(Box(40, 30, 10).edges().filter_by(Axis.Z), 3)
export_step(plate, "plate.step")
```

You do not import this package yourself. It registers with `mechfaber-cad-kernel`, the interface build123d is written on.

There are wheels for Windows x64, Linux x64 (glibc 2.28 or later) and macOS on Apple silicon, for Python 3.10 and later.

Version 2.3.10 is built from [MechFaber.CadKernel](https://github.com/Argentron-Technologies/MechFaber.CadKernel) 0.3.10,
and the same pattern holds for later ones. Part of the [MechFaber](https://mechfaber.com) Community project.

## Licence

LGPL-2.1. The package contains solidcore, which is under the Apache License 2.0. The full texts and notices are in the
package. The MechFaber name and logo are the property of Argentron Technologies Private Limited and are not covered by
these licences.
