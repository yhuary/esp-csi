"""2台のESP32からCSIを同時記録し、動画同期用フラッシュを表示します。

バイナリフレーム（v2，ヘッダー26 byte，すべてlittle-endian）:
    AA 55 | version uint8(=2) | header_len uint8(=26) |
    seq uint32 | timestamp uint32 [μs] | length uint16 |
    rssi int8 | noise_floor int8 | rx_format uint8 |
    flags uint8 (bit0=first_word_invalid, bit1-2=stbc, bit3-4=gain_status) |
    agc_gain uint8 | fft_gain int8 |
    agc_gain_baseline uint8 | fft_gain_baseline int8 |
    compensate_gain float32 | CSI int8 bytes（虚部→実部の順）

CSIは生の値のまま保存します．ゲイン補正は解析時に
csi × compensate_gain で行い，gain_status == 0（基準確定前）の行は捨ててください．

主な仕様:
    - 2台のUARTを別スレッドで同時記録
    - 同期画面の作成後にUARTバッファを消去
    - 共通の記録開始時刻を使用
    - 開始時と終了時に自動フラッシュ
    - 不正なCSI長を検出しても次のヘッダーへ再同期
    - 10分間記録
"""

import csv
import struct
import threading
import time
import tkinter as tk
from datetime import datetime
from pathlib import Path

import serial
from serial.tools import list_ports


# ============================================================
# 1. 設定
# ============================================================

PORTS = {
    "A": "COM6",
    "B": "COM3",
}

BAUDRATE = 2_000_000

# 実験ごとに必ず変更してください。
EXPERIMENT_NAME = "1202実験3_無人_受信機間隔5cm"

# 記録開始前の待機時間
START_DELAY_SECONDS = 15

# CSI取得時間（10分）
SAVE_SECONDS = 600

# 最初のCSIフレームを待つ最大時間
CONNECT_TIMEOUT_SECONDS = 30

# 記録中に1フレームを待つ最大時間
FRAME_TIMEOUT_SECONDS = 5

HEADER = b"\xAA\x55"

# AA 55の後に続くヘッダー（24 byte）
FRAME_VERSION = 2
FRAME_HEADER_LEN = 26
HEADER_REST = struct.Struct("<BBIIHbbBBBbBbf")
assert HEADER_REST.size == FRAME_HEADER_LEN - len(HEADER)

# 現在のESP32が送信するCSI本体の長さ
EXPECTED_CSI_LEN = 228

# 同期時に画面を白くする時間
SYNC_FLASH_SECONDS = 0.5

SAVE_DIR = Path(__file__).resolve().parent / "data"
SAVE_DIR.mkdir(parents=True, exist_ok=True)


RUN_ID = datetime.now().strftime("%Y%m%d_%H%M%S_%f")

SYNC_MARKER_PATH = (
    SAVE_DIR
    / f"sync_markers_{EXPERIMENT_NAME}.csv"
)


# ============================================================
# 2. 共有状態
# ============================================================

start_event = threading.Event()
record_event = threading.Event()
ready_event = threading.Event()
cleared_event = threading.Event()
stop_event = threading.Event()

lock = threading.Lock()

ready_count = 0
cleared_count = 0
start_time = None

errors = []
counts = {receiver: 0 for receiver in PORTS}
invalid_frame_counts = {
    receiver: 0 for receiver in PORTS
}
# ESP32側のseqの飛び（ESP32内でのドロップ＋UARTでの欠落）
seq_gap_counts = {
    receiver: 0 for receiver in PORTS
}


# ============================================================
# 3. 動画同期画面
# ============================================================

class VideoSyncWindow:
    """動画同期用の全画面表示です。"""

    def __init__(self):
        self.marker_number = 0
        self.is_flashing = False
        self.last_marker_time = None

        if SYNC_MARKER_PATH.exists():
            raise FileExistsError(
                "同期マーカーファイルが既にあります: "
                f"{SYNC_MARKER_PATH}\n"
                "EXPERIMENT_NAMEを変更してください。"
            )

        with SYNC_MARKER_PATH.open(
            "w",
            encoding="utf-8",
            newline="",
        ) as destination:
            writer = csv.writer(destination)
            writer.writerow([
                "marker_number",
                "csi_elapsed_time_s",
                "pc_datetime",
                "run_id",
            ])

        self.root = tk.Tk()
        self.root.title("CSI・動画同期")
        self.root.configure(background="black")
        self.root.attributes("-fullscreen", True)
        self.root.attributes("-topmost", True)

        self.label = tk.Label(
            self.root,
            text=(
                "CSI・動画同期\n\n"
                "記録開始まで待機中"
            ),
            font=("Yu Gothic UI", 36, "bold"),
            foreground="white",
            background="black",
            justify="center",
        )
        self.label.pack(expand=True, fill="both")

        self.root.bind("<space>", self.record_marker)
        self.root.bind("<Return>", self.record_marker)
        self.root.bind(
            "<Escape>",
            lambda event: "break",
        )
        self.root.protocol(
            "WM_DELETE_WINDOW",
            lambda: None,
        )
        self.root.focus_force()
        self.process_events()

    def record_marker(self, event=None):
        """同期時刻をCSVへ保存し、画面を白くします。"""
        if start_time is None:
            return

        now = time.monotonic()

        if self.last_marker_time is not None:
            if now - self.last_marker_time < 1.0:
                return

        self.last_marker_time = now
        self.marker_number += 1

        csi_elapsed_time = now - start_time
        pc_datetime = (
            datetime.now()
            .astimezone()
            .isoformat(timespec="microseconds")
        )

        with SYNC_MARKER_PATH.open(
            "a",
            encoding="utf-8",
            newline="",
        ) as destination:
            writer = csv.writer(destination)
            writer.writerow([
                self.marker_number,
                f"{csi_elapsed_time:.6f}",
                pc_datetime,
                RUN_ID,
            ])

        print(
            f"\n同期マーカー{self.marker_number}を記録: "
            f"CSI経過時間={csi_elapsed_time:.6f}秒"
        )

        self.is_flashing = True
        self.root.configure(background="white")
        self.label.configure(
            text=f"SYNC {self.marker_number}",
            foreground="black",
            background="white",
        )
        self.root.update_idletasks()
        self.root.after(
            int(SYNC_FLASH_SECONDS * 1000),
            self.finish_flash,
        )

    def finish_flash(self):
        self.is_flashing = False
        self.root.configure(background="black")
        self.label.configure(
            text=(
                "CSI記録中\n\n"
                f"記録済み同期マーカー: "
                f"{self.marker_number}\n\n"
                "スペースキーで追加同期"
            ),
            foreground="white",
            background="black",
        )

    def show_countdown(self, remaining):
        if self.is_flashing:
            return

        self.label.configure(
            text=(
                "CSI・動画同期\n\n"
                f"記録開始まで: {remaining:02d}秒"
            )
        )

    def update_status(self, elapsed, remaining):
        if self.is_flashing:
            return

        elapsed_minutes, elapsed_seconds = divmod(
            int(elapsed),
            60,
        )
        remaining_minutes, remaining_seconds = divmod(
            max(int(remaining + 0.999), 0),
            60,
        )

        self.label.configure(
            text=(
                "CSI記録中\n\n"
                f"経過時間: {elapsed_minutes:02d}:"
                f"{elapsed_seconds:02d}\n"
                f"残り時間: {remaining_minutes:02d}:"
                f"{remaining_seconds:02d}\n\n"
                f"記録済み同期マーカー: "
                f"{self.marker_number}\n\n"
                "スペースキーで追加同期"
            )
        )

    def process_events(self):
        self.root.update_idletasks()
        self.root.update()

    def close(self):
        try:
            self.root.destroy()
        except tk.TclError:
            pass


# ============================================================
# 4. 共通処理
# ============================================================

def stop_all():
    stop_event.set()
    start_event.set()
    record_event.set()
    ready_event.set()
    cleared_event.set()


def check_ports():
    available_ports = {
        port.device.upper()
        for port in list_ports.comports()
    }

    print("===== COMポート確認 =====")
    print(
        "検出されたポート:",
        ", ".join(sorted(available_ports)) or "なし",
    )

    for receiver, port in PORTS.items():
        if port.upper() not in available_ports:
            raise RuntimeError(
                f"受信機{receiver}: {port}が見つかりません"
            )

        print(
            f"受信機{receiver} ({port}): 検出成功"
        )

    print()


def find_header(
    ser,
    timeout_seconds=FRAME_TIMEOUT_SECONDS,
    deadline=None,
):
    """次のAA 55を1 byteずつ探索します。"""
    previous = None
    timeout_at = time.monotonic() + timeout_seconds

    while not stop_event.is_set():
        now = time.monotonic()

        if deadline is not None and now >= deadline:
            return False

        if now >= timeout_at:
            raise TimeoutError(
                "CSIヘッダーAA 55が"
                f"{timeout_seconds}秒以内に検出されませんでした"
            )

        current = ser.read(1)
        if not current:
            continue

        if (
            previous == HEADER[0]
            and current[0] == HEADER[1]
        ):
            return True

        previous = current[0]

    return False


def read_exact(ser, size, deadline=None):
    """指定されたbyte数を読み込みます。"""
    data = bytearray()
    timeout_at = (
        time.monotonic()
        + FRAME_TIMEOUT_SECONDS
    )

    while len(data) < size and not stop_event.is_set():
        now = time.monotonic()

        if deadline is not None and now >= deadline:
            return None

        if now >= timeout_at:
            raise TimeoutError(
                f"データ読み込み失敗: "
                f"{size} byte中{len(data)} byte受信"
            )

        chunk = ser.read(size - len(data))
        if chunk:
            data.extend(chunk)

    if len(data) == size:
        return bytes(data)

    return None


# ============================================================
# 5. 受信機ごとの記録処理
# ============================================================

def record_receiver(receiver, port):
    global ready_count
    global cleared_count

    filename = SAVE_DIR / (
        f"csi_receiver_{receiver}_{EXPERIMENT_NAME}.csv"
    )

    try:
        if filename.exists():
            raise FileExistsError(
                f"保存先が既にあります: {filename}\n"
                "EXPERIMENT_NAMEを変更してください。"
            )

        print(
            f"受信機{receiver} ({port}): "
            "シリアルポート接続中..."
        )

        with serial.Serial(
            port,
            BAUDRATE,
            timeout=0.1,
        ) as ser:
            print(
                f"受信機{receiver} ({port}): "
                "シリアルポート接続成功"
            )

            time.sleep(1.0)
            ser.reset_input_buffer()

            print(
                f"受信機{receiver} ({port}): CSIフレーム待ち"
            )

            if not find_header(
                ser,
                timeout_seconds=CONNECT_TIMEOUT_SECONDS,
            ):
                return

            print(
                f"受信機{receiver} ({port}): "
                "CSIヘッダー検出成功"
            )

            with lock:
                ready_count += 1
                if ready_count == len(PORTS):
                    ready_event.set()

            start_event.wait()
            if stop_event.is_set():
                return

            # 同期画面作成とカウントダウン後に消去する。
            ser.reset_input_buffer()
            print(
                f"受信機{receiver} ({port}): "
                "UARTバッファクリア完了"
            )

            with lock:
                cleared_count += 1
                if cleared_count == len(PORTS):
                    cleared_event.set()

            record_event.wait()
            if stop_event.is_set():
                return

            deadline = start_time + SAVE_SECONDS

            if not find_header(ser, deadline=deadline):
                return

            print(
                f"受信機{receiver} ({port}): CSI記録開始"
            )

            with filename.open(
                "w",
                encoding="utf-8",
                newline="",
            ) as destination:
                writer = csv.writer(destination)
                writer.writerow([
                    "pc_time",
                    "seq",
                    "esp_timestamp_μs",
                    "len",
                    "rssi",
                    "noise_floor",
                    "rx_format",
                    "first_word_invalid",
                    "stbc",
                    "gain_status",
                    "agc_gain",
                    "fft_gain",
                    "agc_gain_baseline",
                    "fft_gain_baseline",
                    "compensate_gain",
                    "csi",
                ])

                previous_seq = None

                while (
                    time.monotonic() < deadline
                    and not stop_event.is_set()
                ):
                    header_bytes = read_exact(
                        ser,
                        HEADER_REST.size,
                        deadline,
                    )
                    if header_bytes is None:
                        break

                    (
                        version,
                        header_len,
                        seq,
                        esp_timestamp,
                        length,
                        rssi,
                        noise_floor,
                        rx_format,
                        flags,
                        agc_gain,
                        fft_gain,
                        agc_gain_baseline,
                        fft_gain_baseline,
                        compensate_gain,
                    ) = HEADER_REST.unpack(header_bytes)

                    if (
                        version != FRAME_VERSION
                        or header_len != FRAME_HEADER_LEN
                        or length != EXPECTED_CSI_LEN
                    ):
                        invalid_frame_counts[receiver] += 1

                        print(
                            f"\n警告: 受信機{receiver} ({port})で"
                            f"不正なフレーム: version={version}, "
                            f"header_len={header_len}, "
                            f"CSI長={length} byte。"
                            "フレームを破棄して再同期します。"
                        )

                        if not find_header(
                            ser,
                            deadline=deadline,
                        ):
                            break

                        continue

                    raw = read_exact(
                        ser,
                        length,
                        deadline,
                    )
                    if raw is None:
                        break

                    csi = struct.unpack(
                        f"{length}b",
                        raw,
                    )

                    pc_time = time.monotonic() - start_time
                    if pc_time >= SAVE_SECONDS:
                        break

                    if (
                        previous_seq is not None
                        and seq != previous_seq + 1
                    ):
                        seq_gap_counts[receiver] += 1
                    previous_seq = seq

                    writer.writerow([
                        f"{pc_time:.6f}",
                        seq,
                        esp_timestamp,
                        length,
                        rssi,
                        noise_floor,
                        rx_format,
                        flags & 0x01,
                        (flags >> 1) & 0x03,
                        (flags >> 3) & 0x03,
                        agc_gain,
                        fft_gain,
                        agc_gain_baseline,
                        fft_gain_baseline,
                        f"{compensate_gain:.6f}",
                        list(csi),
                    ])
                    counts[receiver] += 1

                    if not find_header(
                        ser,
                        deadline=deadline,
                    ):
                        break

        print(
            f"受信機{receiver}: {counts[receiver]} samples, "
            f"{filename}"
        )

    except Exception as exc:
        message = (
            f"受信機{receiver} ({port}): "
            f"{type(exc).__name__}: {exc}"
        )

        with lock:
            errors.append(message)

        print(f"\nエラー: {message}")
        stop_all()


# ============================================================
# 6. メイン処理
# ============================================================

def wait_with_window(event, sync_window):
    """Tkinter画面を更新しながらイベントを待ちます。"""
    while not event.is_set() and not stop_event.is_set():
        sync_window.process_events()
        stop_event.wait(timeout=0.02)


def main():
    global start_time

    if len(PORTS) != 2 or len(set(PORTS.values())) != 2:
        raise ValueError(
            "PORTSには異なるCOMポートを2つ設定してください"
        )

    try:
        check_ports()
    except RuntimeError as exc:
        print(f"エラー: {exc}")
        return

    threads = [
        threading.Thread(
            target=record_receiver,
            args=(receiver, port),
            name=f"receiver_{receiver}",
        )
        for receiver, port in PORTS.items()
    ]

    interrupted = False
    sync_window = None

    try:
        # 時間のかかるGUI作成をUARTバッファ消去より前に行う。
        sync_window = VideoSyncWindow()

        for thread in threads:
            thread.start()

        wait_with_window(ready_event, sync_window)

        if not stop_event.is_set():
            print("\n両方の受信機が準備できました。")
            print(
                f"{START_DELAY_SECONDS}秒後に記録を開始します。"
            )

            countdown_deadline = (
                time.monotonic()
                + START_DELAY_SECONDS
            )

            while not stop_event.is_set():
                remaining = (
                    countdown_deadline
                    - time.monotonic()
                )

                if remaining <= 0:
                    break

                display_remaining = int(remaining + 0.999)
                sync_window.show_countdown(display_remaining)
                sync_window.process_events()

                print(
                    f"記録開始まで: {display_remaining:2d}秒",
                    end="\r",
                    flush=True,
                )
                stop_event.wait(timeout=0.02)

            print()

        if not stop_event.is_set():
            # GUI作成と待機がすべて終わった後でバッファを消去。
            start_event.set()
            wait_with_window(cleared_event, sync_window)

        if not stop_event.is_set():
            # バッファ消去の直後を公式な0秒にする。
            start_time = time.monotonic()
            record_event.set()

            print(
                f"\n===== CSI記録開始: {SAVE_SECONDS}秒 ====="
            )
            print("\n測定開始フラッシュを実行します")
            sync_window.record_marker()

            last_status_print_time = 0.0

            while not stop_event.is_set():
                elapsed = time.monotonic() - start_time
                remaining = SAVE_SECONDS - elapsed

                if remaining <= 0:
                    print("\n測定終了フラッシュを実行します")
                    sync_window.record_marker()

                    flash_wait_deadline = (
                        time.monotonic()
                        + SYNC_FLASH_SECONDS
                        + 0.1
                    )

                    while time.monotonic() < flash_wait_deadline:
                        sync_window.process_events()
                        time.sleep(0.01)

                    break

                sync_window.update_status(
                    elapsed,
                    remaining,
                )
                sync_window.process_events()

                if elapsed - last_status_print_time >= 1.0:
                    last_status_print_time = elapsed
                    minutes, seconds = divmod(
                        int(remaining + 0.999),
                        60,
                    )

                    print(
                        f"残り時間: {minutes:02d}分{seconds:02d}秒 | "
                        f"A: {counts['A']:7d} samples | "
                        f"B: {counts['B']:7d} samples | "
                        f"不正長 A/B: "
                        f"{invalid_frame_counts['A']}/"
                        f"{invalid_frame_counts['B']} | "
                        f"seq飛び A/B: "
                        f"{seq_gap_counts['A']}/"
                        f"{seq_gap_counts['B']} | "
                        f"同期: {sync_window.marker_number}件",
                        end="\r",
                        flush=True,
                    )

                stop_event.wait(
                    timeout=min(0.02, remaining)
                )

    except KeyboardInterrupt:
        interrupted = True
        print("\nCtrl+Cを検出しました。記録を終了します。")

    finally:
        stop_all()

        for thread in threads:
            if thread.ident is not None:
                thread.join()

        if sync_window is not None:
            sync_window.close()

    print("\n\n===== RESULT =====")

    for receiver, port in PORTS.items():
        print(
            f"受信機{receiver} ({port}): "
            f"{counts[receiver]} samples"
        )
        print(
            f"受信機{receiver}の不正長破棄数: "
            f"{invalid_frame_counts[receiver]}"
        )
        print(
            f"受信機{receiver}のseq飛び回数: "
            f"{seq_gap_counts[receiver]}"
        )

    if start_time is not None:
        elapsed = min(
            time.monotonic() - start_time,
            SAVE_SECONDS,
        )

        if elapsed > 0:
            print(f"\n記録処理の経過時間: {elapsed:.3f}秒")

            for receiver in PORTS:
                rate = counts[receiver] / elapsed
                print(
                    f"受信機{receiver}の平均保存レート: "
                    f"{rate:.2f} samples/s"
                )

    if errors:
        print("\n===== ERROR =====")
        for error in errors:
            print(" -", error)
        print("\nエラーにより記録を中断しました。")
    elif interrupted:
        print("\n手動で記録を終了しました。")
    else:
        print("\n正常終了")
        print("設定記録時間:", SAVE_SECONDS, "秒")

    print("\n保存先:", SAVE_DIR)
    print("実験名:", EXPERIMENT_NAME)
    print("同期マーカー:", SYNC_MARKER_PATH)
    print(
        "\n注: 2台のCSIが同一Wi-Fiパケット由来であることを"
        "保証するものではありません。"
    )


if __name__ == "__main__":
    main()

