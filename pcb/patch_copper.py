"""Prune redundant isolated stitch sites and one single-grid stub after copper fill."""
import json
from pathlib import Path
t=Path(__file__).resolve().parents[1]/'.cache/board1'
tr,vs=json.loads((t/'negotiated.json').read_text())
vs=[v for v in vs if v[0]!='GND' or tuple(v[1:]) not in {(17,37),(15,23),(19,37),(19,27),(21,29),(51,19),(21,25)}]
tr=[v for v in tr if v!=['BOOT0',.16,1,23,37.5,23,37.625]]
(t/'routes.json').write_text(json.dumps([tr,vs]))
