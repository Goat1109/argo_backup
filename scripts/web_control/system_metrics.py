"""On-demand, shared 1 Hz Linux host metrics. No ROS, subprocesses or log writes."""
from pathlib import Path
import os
import shutil
import threading
import time


class SystemMetrics:
    def __init__(self, proc_root='/proc', refresh_s=1.0, storage_path='/'):
        self.proc = Path(proc_root)
        self.refresh_s = refresh_s
        self.storage_path = Path(storage_path)
        self.lock = threading.Lock()
        self.previous_cpu = None
        self.sample_time = None
        self.cached = {}

    def snapshot(self):
        with self.lock:
            now = time.monotonic()
            if self.sample_time is None or now-self.sample_time >= self.refresh_s:
                value = {'cpu_percent': None, 'cpu_cores': os.cpu_count(),
                         'memory_percent': None, 'memory_used_bytes': None,
                         'memory_total_bytes': None, 'ssd_available_bytes': None,
                         'ssd_total_bytes': None, 'error': None}
                try:
                    with (self.proc/'stat').open() as source:
                        row = source.readline().split()
                    if not row or row[0] != 'cpu' or len(row) < 9:
                        raise ValueError('CPU counters unavailable')
                    # guest/guest_nice are already included in user/nice.
                    counters = [int(n) for n in row[1:9]]
                    current = (sum(counters), counters[3]+counters[4])
                    if self.previous_cpu is not None:
                        total = current[0]-self.previous_cpu[0]
                        idle = current[1]-self.previous_cpu[1]
                        if total > 0 and 0 <= idle <= total:
                            value['cpu_percent'] = round(100*(total-idle)/total, 1)
                    self.previous_cpu = current
                    memory = {}
                    with (self.proc/'meminfo').open() as source:
                        for line in source:
                            key, raw = line.split(':', 1)
                            if key in ('MemTotal', 'MemAvailable'):
                                memory[key] = int(raw.split()[0])*1024
                    total, available = memory['MemTotal'], memory['MemAvailable']
                    if total <= 0 or not 0 <= available <= total:
                        raise ValueError('Memory counters unavailable')
                    value.update(memory_total_bytes=total, memory_used_bytes=total-available,
                                 memory_percent=round(100*(total-available)/total, 1))
                except (OSError, ValueError, KeyError, IndexError) as error:
                    value['error'] = str(error)
                try:
                    storage = shutil.disk_usage(self.storage_path)
                    value.update(ssd_available_bytes=storage.free, ssd_total_bytes=storage.total)
                except OSError:
                    pass
                self.cached = value
                self.sample_time = now
            return {**self.cached, 'age_s': max(0.0, now-self.sample_time)}
