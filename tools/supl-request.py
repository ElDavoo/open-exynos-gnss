# SPDX-License-Identifier: MIT
"""Makes the constant parts of the messages in src/supl.c with pycrate (pip install pycrate). usage: supl-request.py [try SERVER FILE]: ask the server with them and keep its answer"""
import sys
from pycrate_asn1dir import ULP, LPP
P = ULP.ULP.ULP_PDU; L = LPP.LPP_PDU_Definitions.LPP_Message
CAP = {'posTechnology': dict(agpsSETassisted=False, agpsSETBased=True, autonomousGPS=False, aflt=False, ecid=False, eotd=False, otdoa=False,
         **{'ver2-PosTechnology-extension': {'gANSSPositionMethods': [{'ganssId': i, 'gANSSPositioningMethodTypes': {'setAssisted': False, 'setBased': True, 'autonomous': False}, 'gANSSSignals': (0x80, 8)} for i in (0, 4)]}}),
       'prefMethod': 'agpsSETBasedPreferred',
       'posProtocol': {'tia801': False, 'rrlp': False, 'rrc': False, 'ver2-PosProtocol-extension': {'lpp': True, 'posProtocolVersionLPP': {'majorVersionField': 12, 'technicalVersionField': 4, 'editorialVersionField': 0}}}}
CELL = {'cellInfo': ('gsmCell', dict(refMCC=1, refMNC=1, refLAC=1, refCI=1)), 'status': 'current'}      # none that exists
def request():
    want = [{'gnss-ID': {'gnss-id': g}, 'gnss-NavigationModelReq': ('reqNavList', {'svReqList': ((1 << 64)-1, 64)})} for g in ('gps', 'galileo', 'glonass', 'bds')]
    want[2]['gnss-AuxiliaryInformationReq'] = {}                                                           # the channels
    L.set_val({'transactionID': {'initiator': 'targetDevice', 'transactionNumber': 1}, 'endTransaction': False, 'sequenceNumber': 0, 'lpp-MessageBody': ('c1', ('requestAssistanceData', {'criticalExtensions': ('c1', ('requestAssistanceData-r9',
        {'a-gnss-RequestAssistanceData': {'gnss-CommonAssistDataReq': {'gnss-IonosphericModelReq': {'klobucharModelReq': (0, 2)}}, 'gnss-GenericAssistDataReq': want}}))}))})
    return L.to_uper()
BODY = {'msSUPLSTART': {'sETCapabilities': CAP, 'locationId': CELL},
        'msSUPLPOSINIT': {'sETCapabilities': CAP, 'locationId': CELL, 'suplpos': {'posPayLoad': ('ver2-PosPayLoad-extension', {'lPPPayload': [request()]})}}, 'msSUPLEND': {}}
def message(name, slp=None):
    v = {'length': 0, 'version': {'maj': 2, 'min': 0, 'servind': 0}, 'sessionID': {'setSessionID': {'sessionId': 1, 'setId': ('imsi', bytes([0, 0]+[0x11]*6))}}, 'message': (name, BODY[name])}
    if slp: v['sessionID']['slpSessionID'] = slp
    P.set_val(v); v['length'] = len(P.to_uper()); P.set_val(v); return P.to_uper()
HEAD = 16+24+2+16+4+64+4                                                                                  # bits before the body, as head() in supl.c writes them without a session of the server
if len(sys.argv) < 2:
    for n in BODY:
        m = message(n); b = bin(int.from_bytes(m, 'big') | 1 << 8*len(m))[3:]; print(n, 'head', hex(int(b[:HEAD], 2))); b = b[HEAD:]; b += '0'*(-len(b) % 8)
        print('static const uint8_t %s[%d] = {' % (n[6:].lower(), len(b)//8), ', '.join('0x%02x' % int(b[i:i+8], 2) for i in range(0, len(b), 8)), '};')
else:
    import socket, ssl
    h, p = sys.argv[2].split(':'); k = ssl.create_default_context().wrap_socket(socket.create_connection((h, int(p)), 10), server_hostname=h); buf = b''; out = open(sys.argv[3], 'wb'); k.sendall(message('msSUPLSTART'))
    while True:
        while len(buf) < 2 or len(buf) < buf[0] << 8 | buf[1]:
            d = k.recv(16384)
            if not d: sys.exit('closed')
            buf += d
        n = buf[0] << 8 | buf[1]; P.from_uper(buf[:n]); v = P.get_val(); name, val = v['message']; print(name, n, 'bytes')
        if name == 'msSUPLPOS': out.write(buf[:n])
        buf = buf[n:]
        if name == 'msSUPLRESPONSE': k.sendall(message('msSUPLPOSINIT', v['sessionID']['slpSessionID']))
        if name == 'msSUPLPOS':
            for q in val['posPayLoad'][1]['lPPPayload']:
                L.from_uper(q); w = L.get_val(); a = w['lpp-MessageBody'][1][1]['criticalExtensions'][1][1]['a-gnss-ProvideAssistanceData']; print(len(q), 'end', w['endTransaction'], {k: str(x)[:150] for k, x in a.get('gnss-CommonAssistData', {}).items()})
                for g in a.get('gnss-GenericAssistData', []): print(g['gnss-ID'], [x for x in g], str(g.get('gnss-AuxiliaryInformation'))[:200])
        if name == 'msSUPLEND': break
