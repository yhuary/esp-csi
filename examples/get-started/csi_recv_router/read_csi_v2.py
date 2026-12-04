"""csi_recv_router（UARTフレーム形式 v2）のバイナリを読み，ゲイン補正したCSIを返す．

使い方:
    from read_csi_v2 import read_frames, to_csi
    meta, raw = read_frames("capture_raw.bin")   # meta: dict of numpy arrays, raw: (N, len) int8
    H = to_csi(meta, raw)                         # (N, n_ltf, 56) complex，補正済み・DC除去済み

前提（2026-12-04にログで確認）:
  - 各サブカリアは int8 の (虚部, 実部) の順．
  - HT20の各LTFは57サブカリアで，バッファ上は -28..28 の昇順．インデックス28がDC（常に0）．
  - len=228 のとき HT-LTF1, HT-LTF2（STBCの空間時間ストリーム1, 2）．
"""
import struct
import numpy as np

MAGIC = b"\xaa\x55"
VERSION = 2
HDR = struct.Struct("<2sBBIIHbbBBBbBbf")  # 26 bytes
assert HDR.size == 26
VALID_LEN = (114, 228)
N_SC = 57
DC_INDEX = 28


def read_frames(path, valid_len=VALID_LEN):
    data = open(path, "rb").read()
    rows, raws, bad = [], [], 0
    i = 0
    while True:
        j = data.find(MAGIC, i)
        if j < 0 or j + HDR.size > len(data):
            break
        (_, ver, hlen, seq, ts, ln, rssi, nf, fmt, flags,
         agc, fft, agc_b, fft_b, comp) = HDR.unpack_from(data, j)
        end = j + hlen + ln
        if ver != VERSION or hlen != HDR.size or ln not in valid_len or end > len(data):
            bad += 1          # 偽のマジックやログ文字列の混入．1バイト進めて再同期
            i = j + 1
            continue
        rows.append((seq, ts, ln, rssi, nf, fmt, flags & 1, (flags >> 1) & 3,
                     (flags >> 3) & 3, agc, fft, agc_b, fft_b, comp))
        raws.append(np.frombuffer(data, np.int8, ln, j + hlen))
        i = end
    names = ["seq", "timestamp", "len", "rssi", "noise_floor", "rx_format",
             "first_word_invalid", "stbc", "gain_status", "agc_gain", "fft_gain",
             "agc_gain_baseline", "fft_gain_baseline", "compensate_gain"]
    arr = np.array(rows, dtype=float).reshape(-1, len(names))
    meta = {n: arr[:, k] for k, n in enumerate(names)}
    meta["resync_skips"] = bad
    return meta, raws


def to_csi(meta, raws, n_ltf=2, drop_uncalibrated=True):
    """ゲイン補正済みCSIを (N, n_ltf, 56) の複素配列で返す．

    drop_uncalibrated=True のとき，基準確定前（gain_status==0）のパケットを捨てる．
    戻り値の keep は meta の何番目の行を使ったかを示す．
    """
    need = 2 * N_SC * n_ltf
    keep = np.array([len(r) == need for r in raws], bool)
    if drop_uncalibrated:
        keep &= meta["gain_status"] != 0
    idx = np.flatnonzero(keep)
    if idx.size == 0:
        return np.empty((0, n_ltf, N_SC - 1), complex), idx
    X = np.stack([raws[k] for k in idx]).astype(float).reshape(-1, n_ltf, N_SC, 2)
    H = X[..., 1] + 1j * X[..., 0]                      # 実部 + j*虚部
    H *= meta["compensate_gain"][idx][:, None, None]     # ゲイン補正
    H = np.delete(H, DC_INDEX, axis=2)                   # DC（CSD角度の格納位置）を除外
    return H, idx


SUBCARRIERS = np.array([k for k in range(-28, 29) if k != 0])  # to_csi の列に対応
