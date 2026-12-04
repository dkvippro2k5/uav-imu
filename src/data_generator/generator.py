"""Sinh tín hiệu IMU "raw bán tổng hợp": sạch + rung theo RPM + bias + nhiễu, qua mô hình cảm biến.

Đầu ra lấy mẫu 2 kHz cho cả gyro và accel, trên một trục thời gian, để khớp định dạng generator chung
(UAV-IMU-COMMON). Ghi file theo định dạng đó: xem common_format.py.

Thứ tự mô phỏng (giống chuỗi phần cứng):
  chuyển động thật + rung + bias + nhiễu  (fs_sim)  ->  bão hòa  ->  low-pass của IMU
  ->  hạ mẫu về ODR  ->  lượng tử 16 bit
"""
import zlib
from dataclasses import asdict, dataclass, replace

import numpy as np
from scipy import signal
from scipy.interpolate import CubicSpline

from .neurobem import G, Flight

DEG = np.pi / 180


@dataclass(frozen=True)
class SensorSpec:
    odr: float            # Hz
    noise_density: float  # đơn vị/sqrt(Hz)
    bias_max: float       # bias hằng, lấy đều trong [-max, max]
    bias_walk: float      # đơn vị/sqrt(s)
    full_scale: float     # bão hòa khi vượt +-full_scale
    lpf_hz: float | None  # tần số cắt low-pass trong IMU; None = không có
    lpf_order: int = 2


# BMI270: nhiễu, offset, thang đo, tần số cắt lấy từ datasheet BST-BMI270-DS000-07
# (gyro: performance mode, bwp=normal; tần số cắt ứng với ODR 3,2 kHz / 1,6 kHz).
# GIẢ ĐỊNH: ODR 2 kHz chung cho cả hai (để khớp định dạng COMMON, không phải ODR gốc của BMI270),
# bậc bộ lọc, bias_walk.
FS_OUT = 2000.0
GYRO_BMI270 = SensorSpec(FS_OUT, 0.007 * DEG, 0.5 * DEG, 5e-4 * DEG, 2000 * DEG, 751.0)
ACC_BMI270 = SensorSpec(FS_OUT, 160e-6 * G, 20e-3 * G, 2e-4, 16 * G, 740.0)


@dataclass(frozen=True)
class VibSpec:
    """GIẢ ĐỊNH, chưa hiệu chuẩn với cảm biến thật: biên độ bậc 1 của mỗi động cơ tại ref_hz."""
    gyro_amp: float = 0.0  # rad/s
    acc_amp: float = 0.0   # m/s^2
    orders: tuple = (1, 2, 3)          # k=3 trùng tần số cánh quét nếu cánh 3 lá
    rel_amp: tuple = (1.0, 0.35, 0.5)  # biên độ tương đối mỗi bậc
    ref_hz: float = 200.0              # biên độ tỉ lệ (f/ref)^2
    # Nhiễu băng rộng (dòng khí, ESC): RMS mỗi trục khi trung bình 4 động cơ ở ref_hz, tỉ lệ mean(Omega^2).
    bb_gyro: float = 0.0               # rad/s
    bb_acc: float = 0.0                # m/s^2
    bb_band: tuple = (50.0, 1000.0)    # Hz
    # Cộng hưởng khung: toàn bộ rung (hài + băng rộng) được khuếch đại res_gain lần tại res_hz.
    res_hz: float = 140.0
    res_q: float = 8.0
    res_gain: float = 1.0              # 1 = không có cộng hưởng


def _level(gyro_dps, acc):
    return VibSpec(gyro_dps * DEG, acc, bb_gyro=0.3 * gyro_dps * DEG, bb_acc=0.3 * acc, res_gain=4.0)


VIB = {
    "none": VibSpec(),
    "light": _level(5, 1.0),
    "medium": _level(15, 4.0),
    "heavy": _level(40, 10.0),
}


@dataclass(frozen=True)
class Config:
    vib: VibSpec
    gyro: SensorSpec = GYRO_BMI270
    acc: SensorSpec = ACC_BMI270
    fs_sim: float = 12000.0  # chia hết cho 2000 và 1000
    airframe_seed: int = 7  # cố định: cùng một "thân máy" cho mọi chuyến bay
    seed: int = 0


def make_cases():
    """Các ca thí nghiệm. *_alias: bỏ low-pass, lấy mẫu 1 kHz; *_sat: chọn sai thang đo accel (±4 g)."""
    c = {k: Config(VIB[k]) for k in ("light", "medium", "heavy")}
    c["medium_alias"] = Config(
        VIB["medium"],
        gyro=replace(GYRO_BMI270, odr=1000.0, lpf_hz=None),
        acc=replace(ACC_BMI270, odr=1000.0, lpf_hz=None))
    c["heavy_sat"] = Config(VIB["heavy"], acc=replace(ACC_BMI270, full_scale=4 * G))
    return c


def vibration(speed, phase, amp, spec, gain, phi0):
    """Rung (n,3). speed, phase: (n,4) rad/s và rad; gain, phi0: (4, số bậc, 3)."""
    out = np.zeros((len(speed), 3))
    if amp == 0:
        return out
    for m in range(4):
        scale = amp * (speed[:, m] / (2 * np.pi * spec.ref_hz)) ** 2
        for j, (k, rel) in enumerate(zip(spec.orders, spec.rel_amp)):
            out += (scale * rel)[:, None] * gain[m, j] * np.sin(k * phase[:, m, None] + phi0[m, j])
    return out


def broadband(speed, rms, spec, fs_sim, rng):
    """Nhiễu thông dải (n,3), RMS = rms * mean_m(Omega_m^2) / (2*pi*ref)^2."""
    if rms == 0:
        return np.zeros((len(speed), 3))
    sos = signal.butter(2, spec.bb_band, btype="bandpass", fs=fs_sim, output="sos")
    w = signal.sosfiltfilt(sos, rng.normal(size=(len(speed), 3)), axis=0)
    w /= w[len(w) // 10:].std(0)
    scale = rms * np.mean(speed**2, axis=1) / (2 * np.pi * spec.ref_hz) ** 2
    return scale[:, None] * w


def frame_resonance(x, spec, fs_sim):
    """x + (G-1) * thông dải hẹp tại res_hz: biên độ nhân G tại cộng hưởng, ~1 ở xa."""
    if spec.res_gain == 1 or not x.any():
        return x
    b, a = signal.iirpeak(spec.res_hz, spec.res_q, fs=fs_sim)
    return x + (spec.res_gain - 1) * signal.lfilter(b, a, x, axis=0)


def lowpass(y, spec, fs_sim):
    """Low-pass trong IMU (nhân quả, khởi tạo ở trạng thái ổn định theo mẫu đầu). Tuyến tính theo y."""
    if not spec.lpf_hz:
        return y
    sos = signal.butter(spec.lpf_order, spec.lpf_hz, fs=fs_sim, output="sos")
    zi = signal.sosfilt_zi(sos)[:, :, None] * y[0]
    return signal.sosfilt(sos, y, axis=0, zi=zi)[0]


def sense(x, spec, fs_sim, rng):
    """Mô hình cảm biến cho tín hiệu vật lý x (n,3) ở fs_sim.

    Trả về (đo được, bias, tỉ lệ mẫu bão hòa).
    """
    step = round(fs_sim / spec.odr)
    if abs(fs_sim / spec.odr - step) > 1e-9:
        raise ValueError(f"fs_sim={fs_sim} không chia hết cho ODR={spec.odr}")
    bias = rng.uniform(-spec.bias_max, spec.bias_max, 3) + np.cumsum(
        rng.normal(0, spec.bias_walk / np.sqrt(fs_sim), x.shape), axis=0)
    y = x + bias + rng.normal(0, spec.noise_density * np.sqrt(fs_sim / 2), x.shape)
    sat = float(np.mean(np.any(abs(y) >= spec.full_scale, axis=1)))
    y = np.clip(y, -spec.full_scale, spec.full_scale)
    y = lowpass(y, spec, fs_sim)
    lsb = spec.full_scale / 32768
    return np.round(y[::step] / lsb) * lsb, bias[::step], sat


def generate(flight: Flight, cfg: Config, case: str = ""):
    """Trả về dict gồm *_meas (bẩn), *_true (sạch, cùng thời điểm), rung, bias, RPM và tham số."""
    root = np.random.SeedSequence([zlib.crc32(flight.name.encode()), cfg.seed])
    rng_phase, rng_gyro, rng_acc, rng_bb = (np.random.default_rng(s) for s in root.spawn(4))
    rng_air = np.random.default_rng(cfg.airframe_seed)

    t = np.arange(int(np.floor(flight.t[-1] * cfg.fs_sim + 1e-6)) + 1) / cfg.fs_sim
    # Spline bậc 3: nguồn 400 Hz gần như không có năng lượng trên 60 Hz nên nội suy an toàn.
    truth = {"gyro": CubicSpline(flight.t, flight.gyro)(t),
             "acc": CubicSpline(flight.t, flight.acc)(t)}
    sp = CubicSpline(flight.t, flight.motor)
    speed, phase = sp(t), sp.antiderivative()(t)  # pha = tích phân của tốc độ, không phải omega*t

    shape = (4, len(cfg.vib.orders), 3)
    out = {"case": case, "flight": flight.name, "config": asdict(cfg)}
    for name, spec, amp, bb, rng in (
            ("gyro", cfg.gyro, cfg.vib.gyro_amp, cfg.vib.bb_gyro, rng_gyro),
            ("acc", cfg.acc, cfg.vib.acc_amp, cfg.vib.bb_acc, rng_acc)):
        gain = rng_air.uniform(0.4, 1.0, shape)           # thuộc về thân máy
        phi0 = rng_phase.uniform(0, 2 * np.pi, shape)     # thuộc về chuyến bay
        vib = vibration(speed, phase, amp, cfg.vib, gain, phi0)
        vib = vib + broadband(speed, bb, cfg.vib, cfg.fs_sim, rng_bb)
        vib = frame_resonance(vib, cfg.vib, cfg.fs_sim)
        meas, bias, sat = sense(truth[name] + vib, spec, cfg.fs_sim, rng)
        step = round(cfg.fs_sim / spec.odr)
        # *_vib: rung như nó có mặt trong meas (đã qua low-pass của IMU và hạ mẫu, chưa lượng tử / bão hòa),
        # để meas - true - vib chỉ còn nhiễu, bias, lượng tử, bão hòa và độ trễ low-pass trên chuyển động.
        out |= {f"t_{name}": t[::step], f"{name}_meas": meas, f"{name}_true": truth[name][::step],
                f"{name}_vib": lowpass(vib, spec, cfg.fs_sim)[::step], f"{name}_vib_prefilter": vib[::step],
                f"{name}_bias": bias, f"{name}_sat_frac": sat,
                f"motor_{name}": speed[::step]}
    return out
