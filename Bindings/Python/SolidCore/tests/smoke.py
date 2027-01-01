"""The wheel loads and its kernel models a part. It needs only the wheel and numpy; the full tests of the Python side are
in mechfaber-build123d, which runs them on this wheel."""
import math

from mechfaber_cad_solidcore import _native

kernel = _native.select("solidcore")
box = kernel.box((10, 10, 10))
edges = box.edge_columns()
upright = next(i for i in range(edges["count"]) if abs(edges["end"][i][2] - edges["start"][i][2]) > 1)
rounded = kernel.fillet(box, [upright], 2.0).shape

by_hand = 1000 - 40 * (1 - math.pi / 4)
assert math.isclose(rounded.volume, by_hand, rel_tol=1e-9), (rounded.volume, by_hand)
print(f"{kernel.version}: a 10 mm cube with one edge rounded holds {rounded.volume:.6f} mm3, as worked out by hand")
