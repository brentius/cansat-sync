"""Verify this document's build/claims, not CanSat mission performance."""
from pathlib import Path
import hashlib
import json
import math
import re
import sys

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / 'code'))
from cansat.telemetry import PACKET_SIZE, Telemetry, encode, decode

tex = ROOT / 'output/pdf/pdr/cansat_pdr_preliminary.tex'
source = tex.read_text(encoding='utf-8')
code = re.search(r'\\begin\{lstlisting\}\[language=Python\]\n(.*?)\\end\{lstlisting\}', source, re.S).group(1)
namespace = {}
exec(compile(code, str(tex), 'exec'), namespace)
accept = namespace['accept_packet']
valid = encode(Telemetry(pressure_pa=101325, temperature_c=20))
bad_crc = bytearray(valid)
bad_crc[10] ^= 1
foreign = encode(Telemetry(), magic=0xC6)
assert PACKET_SIZE == 40
assert accept(valid)[1] is True
assert accept(valid[:-1]) is None
assert accept(bytes(bad_crc)) is None
assert accept(foreign) is None
assert accept(encode(Telemetry()))[1] is False
area = 2 * .335 * 9.81 / (1.225 * .75 * 11**2)
diameter = math.sqrt(4 * area / math.pi)
settling_height = -(11**2 / (2*9.81)) * math.log(1-.95**2)
assert abs(area-.0591) < .0001
assert abs(diameter-.274) < .001
assert abs(settling_height-14.4) < .1

from pypdf import PdfReader
pdf = ROOT / 'output/pdf/cansat_pdr_preliminary.pdf'
reader = PdfReader(pdf)
texts = [p.extract_text() or '' for p in reader.pages]
assert len(texts) == 13, f'Expected cover + 8 main + 4 appendix, got {len(texts)}'
expected = {1:'Team & Mission',2:'Software Design',3:'Project Planning',
 4:'Mechanical Design',5:'Electrical Design',6:'Landing & Recovery',
 7:'Testing',8:'Outreach',9:'Requirements-to-evidence',
 10:'Budgets and interface',11:'Software evidence',12:'References and AI-use'}
for page, heading in expected.items():
    assert heading in texts[page], (page+1, heading)
assert 'not present in this checkout' in texts[11]
log_path = pdf.with_suffix('.log')
log = log_path.read_text(encoding='utf-8',errors='replace')
assert not re.search(r'Overfull \\[hv]box|undefined references|Missing character|^!',log,re.M), 'Build/layout warning'
sources = ['README.md','BOTS/PLANS/README.md','BOTS/PLANS/PDR_2026-27_PLAN.md',
 'wiki/mission/design_baseline.md','wiki/mission/trn_secondary_mission_proposal.md',
 'wiki/software/flight_software.md','wiki/hardware/board_bom_summary.md',
 'wiki/hardware/flight_computer_bom.md','wiki/hardware/mass_power_budget.md',
 'wiki/software/stm32_pi_link_protocol.md','wiki/regulations_2026-27_changes.md',
 'code/cansat/telemetry.py','code/cansat/link.py','code/firmware/stm32/app/config.h',
 'sim/systems/budget.py']
def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()
result = {'document_only':True,'date':'2026-11-14','pdf_pages':len(texts),
 'main_pages':8,'appendix_pages':4,'decoder_cases_passed':5,
 'calculated_canopy_area_m2':area,'equivalent_diameter_m':diameter,
 'calculated_95pct_settling_height_m':settling_height,
 'head_baseline':'702439e456775dc6e8673f02be7a0e1375dcf61a plus existing local changes',
 'source_sha256':{s:digest(ROOT/s) for s in sources},
 'pdf_sha256':digest(pdf),'tex_sha256':digest(tex),
 'reported_software_logs_present':(ROOT/'code/firmware/stm32/build/verification/20261029T065846Z-120b7a9d').exists(),
 'no_new_physical_measurements':True,'no_simulation_reruns':True,
 'visual_review':'See handoff; raster pages reviewed separately.'}
(HERE/'verification.json').write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
(HERE/'rendered_text.txt').write_text('\n\n'.join(f'PAGE {i+1}\n{t}' for i,t in enumerate(texts)),encoding='utf-8')
print(json.dumps({k:v for k,v in result.items() if k != 'source_sha256'},indent=2))
