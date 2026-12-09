"""Reduced-order hardware models. Assumed parameters are listed in settings.json.

No position/velocity is imposed on the robot: only bounded joint torques.
Times are simulation seconds; queues model the shared bus and PWM phase.
"""
from collections import deque
import heapq
import math
import bootstrap
import numpy as np
from model import JOINT_NAMES


class I2CBus:
    def __init__(self, cfg):
        self.hz = cfg["i2c_hz"]
        self.overhead = cfg["i2c_overhead_s_estimated"]
        self.free_at = 0.0
        self.busy_time = 0.0

    def reserve(self, requested, byte_count):
        start = max(requested, self.free_at)
        duration = byte_count*9/self.hz+self.overhead
        self.free_at = start+duration
        self.busy_time += duration
        return start, self.free_at


class PCA9685:
    """STOP-latched register writes; decode the next complete PWM pulse.

    A mid-pulse register edit can alter that pulse on real hardware. That
    waveform-dependent behaviour is deliberately approximated by waiting for
    the next full pulse, not claimed as an extra PCA register latch delay.
    """
    def __init__(self, cfg, limits, initial):
        c, s = cfg["control"], cfg["servo"]
        self.mode = c["pca_write_mode"]
        self.prescale = int(round(c["pca_oscillator_hz"]/(4096*c["pwm_hz"]))) - 1
        if not 3 <= self.prescale <= 255:
            raise ValueError("PCA9685 prescaler out of range")
        self.tick = (self.prescale+1)/c["pca_oscillator_hz"]
        self.period = self.tick*4096
        self.low_us, self.high_us = s["pulse_endpoints_us_assumed"]
        self.lo, self.hi = np.radians(s["physical_range_deg"])
        self.limits = limits
        self.calibrated = "calibration" in s
        self.channels = np.arange(len(initial))
        if self.calibrated:
            records = np.array([s["calibration"]["joints"][name] for name in JOINT_NAMES])
            channel, low, low_count, self.zero, high, high_count = records.T
            self.channels = channel.astype(int)
            self.low_gain = (low_count-self.zero)/np.radians(low)
            self.high_gain = (high_count-self.zero)/np.radians(high)
        self.registers = np.full(16 if self.calibrated else len(initial), 4096, dtype=int)
        self.registers[self.channels] = self.encode(initial)
        self.targets = self.decode(self.registers[self.channels])
        self.origin_times = np.zeros(len(initial))
        self.writes = []
        self.pulses = []
        self.sequence = 0
        self.next_frame = 0.0
        self.repeatability_rad = None
        self.rng = np.random.default_rng(c["seed"]+2)
        self.last_latency = np.zeros(len(initial))
        self.max_latency = 0.0

    def encode(self, angles):
        angles = np.clip(angles, self.limits[:, 0], self.limits[:, 1])
        if self.calibrated:
            counts = self.zero + angles*np.where(angles < 0, self.low_gain, self.high_gain)
            return np.floor(counts + .5).astype(int)  # firmware lroundf for positive counts
        width = self.low_us+(np.clip(angles, self.lo, self.hi)-self.lo)/(self.hi-self.lo)*(self.high_us-self.low_us)
        return np.clip(np.rint(width*1e-6/self.tick), 1, 4095).astype(int)

    def decode(self, counts):
        if self.calibrated:
            delta = np.asarray(counts)-self.zero
            angles = delta/np.where(delta*self.low_gain < 0, self.low_gain, self.high_gain)
            return np.clip(angles, *self.limits.T)
        angle = self.lo+(np.asarray(counts)*self.tick*1e6-self.low_us)/(self.high_us-self.low_us)*(self.hi-self.lo)
        return np.clip(angle, self.limits[:, 0], self.limits[:, 1])

    def submit(self, now, angles, bus, requested_at):
        counts = self.encode(angles)
        groups = [np.arange(len(counts))] if self.mode == "burst" else [np.array([i]) for i in range(len(counts))]
        for indices in groups:
            width = len(self.registers) if self.mode == "burst" else len(indices)
            _, end = bus.reserve(now, 2+4*width)
            self.sequence += 1
            heapq.heappush(self.writes, (end, self.sequence, indices, counts[indices], requested_at))

    def _apply_writes(self, time):
        while self.writes and self.writes[0][0] <= time+1e-12:
            _, _, indices, counts, source = heapq.heappop(self.writes)
            self.registers[self.channels[indices]] = counts
            self.origin_times[indices] = source

    def advance(self, now):
        while self.next_frame <= now+1e-12:
            self._apply_writes(self.next_frame)
            counts = self.registers[self.channels]
            angles = self.decode(counts)
            if self.repeatability_rad is not None:
                # Effective servo setpoint scatter per complete PWM frame.
                # Register counts keep the commissioned angle-to-pulse mapping.
                angles = np.clip(angles+self.rng.uniform(-self.repeatability_rad, self.repeatability_rad),
                                 *self.limits.T)
            for i, count in enumerate(counts):
                self.sequence += 1
                heapq.heappush(self.pulses, (self.next_frame+count*self.tick, self.sequence,
                                           i, angles[i], self.origin_times[i]))
            self.next_frame += self.period
        self._apply_writes(now)
        while self.pulses and self.pulses[0][0] <= now+1e-12:
            end, _, i, angle, source = heapq.heappop(self.pulses)
            self.targets[i] = angle
            self.last_latency[i] = end-source
            self.max_latency = max(self.max_latency, end-source)


class MG996R:
    def __init__(self, cfg, count=12):
        self.cfg = cfg["servo"]
        self.stall = self.cfg["stall_torque_nm"]
        self.speed = self.cfg["no_load_speed_rad_s"]
        self.drive = np.zeros(count)
        self.torque = np.zeros(count)
        self.load_squared = np.zeros(count)
        self.current_estimate = np.zeros(count)
        self.backlash = None
        self.transmitted = None
        travel_deg = np.ptp(self.cfg["physical_range_deg"])
        self.deadband = math.radians(travel_deg)*self.cfg["deadband_us"]/np.ptp(self.cfg["pulse_endpoints_us_assumed"])
        self.measured_deadbands = None
        if "calibration" in self.cfg:
            timing = cfg["control"]
            ticks_per_frame = round(timing["pca_oscillator_hz"]/(4096*timing["pwm_hz"]))
            ticks = self.cfg["deadband_us"]*1e-6*timing["pca_oscillator_hz"]/ticks_per_frame
            records = np.array([self.cfg["calibration"]["joints"][name] for name in JOINT_NAMES])
            _, low, low_count, zero, high, high_count = records.T
            self.measured_deadbands = (np.abs(np.radians(low)*ticks/(low_count-zero)),
                                       np.abs(np.radians(high)*ticks/(high_count-zero)))

    def update(self, target, position, velocity, dt):
        s = self.cfg
        if self.backlash is not None:
            if self.transmitted is None:
                self.transmitted = position.copy()
            self.transmitted = np.clip(self.transmitted, target-self.backlash, target+self.backlash)
            target = self.transmitted
        error = np.asarray(target)-position
        deadband = (self.deadband if self.measured_deadbands is None else
                    np.where(np.asarray(target) < 0, *self.measured_deadbands))
        error = np.where(np.abs(error)<deadband/2, 0, error)
        demand = np.clip((s["position_gain_nm_rad"]*error-s["extra_damping_nm_s_rad"]*velocity)/self.stall, -1, 1)
        alpha = 1-math.exp(-dt/max(1e-9, s["response_time_s"]))
        self.drive += alpha*(demand-self.drive)
        # DC motor approximation: torque-speed line with bounded current.
        # External loads can back-drive faster than no-load speed; braking
        # remains bounded, rather than artificially clamping joint velocity.
        self.torque = np.clip(self.stall*(self.drive-velocity/self.speed), -self.stall, self.stall)
        fraction = np.abs(self.torque)/self.stall
        self.load_squared += (1-math.exp(-dt/5))*(fraction**2-self.load_squared)
        # Qualitative current estimate, not a supply or thermal certification.
        self.current_estimate = np.clip(s["idle_current_a"]+(s["no_load_current_a"]-s["idle_current_a"])*np.minimum(np.abs(velocity)/self.speed, 1)
                                        +(s["stall_current_a"]-s["idle_current_a"])*fraction,
                                        s["idle_current_a"], s["stall_current_a"])
        return self.torque


class MPU6050:
    """100 Hz register output, 16-bit scaling, low-pass, bias and white noise.

    First-order DLPF surrogate plus residual transport delay approximates
    the published DC group delay; this is not the chip's exact filter kernel.
    """
    def __init__(self, cfg):
        self.cfg = cfg["imu"]
        self.rng = np.random.default_rng(cfg["control"]["seed"])
        self.period = 1/self.cfg["sample_hz"]
        self.next_sample = 0.0
        self.filtered = np.array([0, 0, 9.81, 0, 0, 0.], dtype=float)
        self.history = deque()
        self.latest = self.filtered.copy()
        self.sample_time = 0.0
        c = self.cfg
        self.tau = np.array([1/(2*math.pi*c["accel_bandwidth_hz"])]*3+[1/(2*math.pi*c["gyro_bandwidth_hz"])]*3)
        self.delays = np.maximum(0, np.array([c["accel_group_delay_s"]]*3+[c["gyro_group_delay_s"]]*3)-self.tau)
        self.bias = np.r_[np.array(c["accel_bias_g_assumed"])*9.81, np.radians(c["gyro_bias_deg_s_assumed"])]
        self.density = np.array([c["accel_noise_density_g_sqrt_hz"]*9.81]*3+[math.radians(c["gyro_noise_density_deg_s_sqrt_hz"])]*3)
        self.scale = np.array([c["accel_counts_per_g"]/9.81]*3+[c["gyro_counts_per_deg_s"]*180/math.pi]*3)

    def advance(self, now, acceleration, gyro, dt):
        signal = np.r_[acceleration, gyro]+self.bias+self.rng.normal(size=6)*self.density/math.sqrt(2*dt)
        self.filtered += (1-np.exp(-dt/self.tau))*(signal-self.filtered)
        self.history.append((now, self.filtered.copy()))
        while len(self.history)>2 and self.history[1][0] < now-.025:
            self.history.popleft()
        if now+1e-12 >= self.next_sample:
            times = [x[0] for x in self.history]
            values = np.array([x[1] for x in self.history])
            delayed = np.array([np.interp(now-self.delays[i], times, values[:, i]) for i in range(6)])
            counts = np.clip(np.rint(delayed*self.scale), -32768, 32767)
            self.latest = counts/self.scale
            self.sample_time = now
            self.next_sample += self.period

