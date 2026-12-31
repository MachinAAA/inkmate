import xml.etree.ElementTree as ET, json

ROOT = r'D:/prowork/2026-12-29-20-39-26'
for name in ('mainboard', 'dock'):
    p = rf'{ROOT}/hardware/{name}/{name}_net.xml'
    r = ET.parse(p).getroot()
    pin_net = {}
    for nets in r.iter('nets'):
        for net in nets.findall('net'):
            nn = net.get('name')
            for nd in net.findall('node'):
                pin_net[(nd.get('ref'), nd.get('pin'))] = nn
    fps = {}
    vals = {}
    for comp in r.iter('comp'):
        rf = comp.get('ref')
        fps[rf] = (comp.findtext('footprint') or '').strip()
        vals[rf] = (comp.findtext('value') or '').strip()
    out = {'pin_net': {f'{k[0]}|{k[1]}': v for k, v in pin_net.items()}, 'footprints': fps, 'values': vals}
    json.dump(out, open(rf'{ROOT}/scripts/{name}_netmap.json', 'w'), ensure_ascii=False, indent=1)
    print(name, 'exported netmap pins:', len(pin_net), 'comps:', len(fps))
