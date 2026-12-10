"""Minimal ArduPilot DataFlash (.BIN) reader: pulls a few message types out of a log without pymavlink.

A log is a stream of records, each `0xA3 0x95 <msg id>` followed by a payload whose layout is declared by FMT
records (message 128) earlier in the file. Records of types that weren't asked for are skipped by their length, so
a 200 MB log takes seconds rather than minutes.
"""

import mmap
from array import array
import struct
from pathlib import Path
from typing import Dict, Sequence, Union

HEAD = b'\xa3\x95'
FMT_ID = 128
FMT_STRUCT = struct.Struct('<BB4s16s64s')  # Type, Length, Name, Format, Columns

# DataFlash format characters -> struct codes, and the scale DFReader applies to them
FORMAT_CODES = {
    'a': '64s', 'b': 'b', 'B': 'B', 'h': 'h', 'H': 'H', 'i': 'i', 'I': 'I', 'f': 'f', 'd': 'd',
    'n': '4s', 'N': '16s', 'Z': '64s', 'c': 'h', 'C': 'H', 'e': 'i', 'E': 'I', 'L': 'i', 'M': 'B',
    'q': 'q', 'Q': 'Q',
}
FORMAT_SCALE = {'c': 0.01, 'C': 0.01, 'e': 0.01, 'E': 0.01, 'L': 1e-7}


def _text(raw: bytes) -> str:
    return raw.split(b'\0', 1)[0].decode('ascii', 'replace')


def read_messages(path: Path, wanted: Dict[str, Sequence[str]]) -> Dict[str, Dict[str, Union[array, list]]]:
    """Columns of the wanted messages: {name: {field: [values in log order]}}.

    wanted maps a message name to the fields to keep, e.g. {'IMU': ('TimeUS', 'I', 'AccZ')}. A message type or field
    the log doesn't have comes back empty / missing. Numbers come back in array('d') (compact: a long log has
    millions), text fields as a list of str.
    """
    out = {name: {} for name in wanted}
    lengths = [0] * 256  # Record length (incl. 3-byte header) per message id; 0 = not declared yet
    lengths[FMT_ID] = 3 + FMT_STRUCT.size
    decoders = {}  # msg id -> (struct, [(name, column index, scale, is_text)], out columns)

    with open(path, 'rb') as f:
        try:
            buf = mmap.mmap(f.fileno(), 0, access=mmap.ACCESS_READ)
        except ValueError:  # Empty file
            return out
        with buf:
            n = len(buf)
            pos = 0
            while pos + 3 <= n:
                if buf[pos] != 0xA3 or buf[pos + 1] != 0x95:
                    pos = buf.find(HEAD, pos + 1)  # Corrupt or truncated record: resynchronise
                    if pos < 0:
                        break
                    continue
                msg_id = buf[pos + 2]
                length = lengths[msg_id]
                if not length:
                    pos = buf.find(HEAD, pos + 1)
                    if pos < 0:
                        break
                    continue
                if pos + length > n:
                    break  # Last record cut off when the log was closed
                dec = decoders.get(msg_id)
                if dec is not None:
                    values = dec[0].unpack_from(buf, pos + 3)
                    for name, col, scale, is_text in dec[1]:
                        v = values[col]
                        dec[2][name].append(_text(v) if is_text else v * scale if scale != 1 else v)
                elif msg_id == FMT_ID:
                    mtype, mlen, name, fmt, cols = FMT_STRUCT.unpack_from(buf, pos + 3)
                    name, fmt = _text(name), _text(fmt)
                    try:
                        st = struct.Struct('<' + ''.join(FORMAT_CODES[c] for c in fmt))
                    except KeyError:
                        st = None  # Unknown format character: the type can still be skipped by length
                    lengths[mtype] = mlen
                    if name in wanted and st is not None and st.size == mlen - 3:
                        columns = _text(cols).split(',')
                        fields = [(c, i, FORMAT_SCALE.get(fmt[i], 1), fmt[i] in 'nNZ')
                                  for i, c in enumerate(columns) if c in wanted[name]]
                        for c, _, _, is_text in fields:
                            out[name].setdefault(c, [] if is_text else array('d'))
                        decoders[mtype] = (st, fields, out[name])
                pos += length
    return out
