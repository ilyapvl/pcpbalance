import serial
import serial.tools.list_ports
import numpy as np
import matplotlib.pyplot as plt
from scipy.fft import fft, fftfreq
from scipy.signal import find_peaks
import time
from collections import deque
from datetime import datetime
import re

class SerialPortFinder:
    @staticmethod
    def find_arduino_port(preferred_port=None):
        print("Поиск доступных COM-портов...")
        ports = serial.tools.list_ports.comports()
        available_ports = []
        for port in ports:
            print(f"  Найден порт: {port.device} - {port.description}")
            available_ports.append(port.device)
        if not available_ports:
            print("Не найдено ни одного COM-порта!")
            return None
        if preferred_port and preferred_port in available_ports:
            print(f"Используется предпочтительный порт: {preferred_port}")
            return preferred_port
        arduino_keywords = ['arduino', 'ch340', 'ft232', 'cp210', 'usb serial']
        for port in ports:
            port_description = port.description.lower()
            if any(keyword in port_description for keyword in arduino_keywords):
                print(f"Найдено Arduino-устройство: {port.device} ({port.description})")
                return port.device
        print("Arduino не идентифицирован автоматически, пробуем подключиться к портам...")
        for port_device in available_ports:
            if SerialPortFinder.test_port(port_device, 2000000):
                print(f"Успешное подключение к порту: {port_device}")
                return port_device
        print("Не удалось найти рабочий порт!")
        return None

class VibrationAnalyzer:
    def __init__(self, port=SerialPortFinder.find_arduino_port(), baudrate=2000000, update_interval=1.0):
        self.ACCEL_SCALE = 2.0 / 256.0
        self.ANGLE_SCALE = 360.0 / 4096.0
        self.update_interval = update_interval
        self.sample_rate = 0
        self.last_update = time.time()
        self.buffer_size = 2000
        self.timestamps = deque(maxlen=self.buffer_size)
        self.accel1 = deque(maxlen=self.buffer_size)
        self.accel2 = deque(maxlen=self.buffer_size)
        self.angles = deque(maxlen=self.buffer_size)
        self.lines_processed = 0
        self.lines_failed = 0
        try:
            self.ser = serial.Serial(
                port=port,
                baudrate=baudrate,
                timeout=0.1,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                bytesize=serial.EIGHTBITS
            )
            print(f"Подключено к {port}")
            time.sleep(2)
            self.ser.reset_input_buffer()
        except Exception as e:
            print(f"Ошибка подключения к {port}: {e}")
            self.ser = None
        self.setup_plots()
        
    def setup_plots(self):
        plt.ion()
        self.fig = plt.figure(figsize=(14, 10))
        gs = self.fig.add_gridspec(3, 2, height_ratios=[1, 1, 0.3])
        self.ax1 = self.fig.add_subplot(gs[0, 0])
        self.ax2 = self.fig.add_subplot(gs[0, 1])
        self.ax3 = self.fig.add_subplot(gs[1, 0])
        self.ax4 = self.fig.add_subplot(gs[1, 1])
        self.ax5 = self.fig.add_subplot(gs[2, :])
        self.ax5.axis('off')
        plt.tight_layout()
        
    def robust_int_parse(self, s):
        try:
            s_clean = re.sub(r'[^\d-]', '', s)
            if s_clean and s_clean != '-':
                return int(s_clean)
            return 0
        except:
            return 0
    
    def parse_line(self, line):
        line = line.strip()
        if not line or line.startswith('#') or line.startswith('START'):
            return None
        parts = line.split(',')
        if len(parts) != 8:
            self.lines_failed += 1
            if self.lines_failed % 100 == 0:
                print(f"Неверный формат: {len(parts)} элементов в строке: {line[:50]}...")
            return None
        try:
            data = [self.robust_int_parse(p) for p in parts]
            if any(abs(val) > 1000000 for val in data):
                return None
            timestamp = data[0]
            ax1 = np.clip(data[1] * self.ACCEL_SCALE, -2, 2)
            ay1 = np.clip(data[2] * self.ACCEL_SCALE, -2, 2)
            az1 = np.clip(data[3] * self.ACCEL_SCALE, -2, 2)
            ax2 = np.clip(data[4] * self.ACCEL_SCALE, -2, 2)
            ay2 = np.clip(data[5] * self.ACCEL_SCALE, -2, 2)
            az2 = np.clip(data[6] * self.ACCEL_SCALE, -2, 2)
            angle_raw = data[7] % 4096
            angle = angle_raw * self.ANGLE_SCALE % 360
            self.lines_processed += 1
            return {
                'timestamp': timestamp,
                'accel1': [ax1, ay1, az1],
                'accel2': [ax2, ay2, az2],
                'angle': angle
            }
        except Exception as e:
            self.lines_failed += 1
            if self.lines_failed % 100 == 0:
                print(f"Ошибка парсинга в строке {line[:50]}...: {e}")
            return None
    
    def find_vibration_phase(self, acceleration, angles):
        if len(acceleration) < 20:
            return 0, 0, np.array([]), np.array([])
        try:
            num_points = 360
            angle_grid = np.linspace(0, 360, num_points, endpoint=False)
            angles_norm = np.array(angles) % 360
            sort_idx = np.argsort(angles_norm)
            angles_sorted = angles_norm[sort_idx]
            accel_sorted = np.array(acceleration)[sort_idx]
            angles_extended = np.concatenate([angles_sorted - 360, angles_sorted, angles_sorted + 360])
            accel_extended = np.concatenate([accel_sorted, accel_sorted, accel_sorted])
            accel_interp = np.interp(angle_grid, angles_extended, accel_extended)
            max_idx = np.argmax(np.abs(accel_interp))
            phase_angle = angle_grid[max_idx]
            amplitude = accel_interp[max_idx]
            return phase_angle, amplitude, angle_grid, accel_interp
        except Exception as e:
            print(f"Ошибка в find_vibration_phase: {e}")
            return 0, 0, np.array([]), np.array([])
    
    def analyze_one_revolution(self):
        if len(self.angles) < 100:
            return None
        try:
            angles_array = np.array(self.angles)
            timestamps_array = np.array(self.timestamps)
            zero_crossings = []
            for i in range(1, len(angles_array)):
                if angles_array[i-1] > 350 and angles_array[i] < 10:
                    zero_crossings.append(i)
            if len(zero_crossings) < 2:
                min_angle = max(0, angles_array[-1] - 360)
                mask = angles_array >= min_angle
                if np.sum(mask) < 20:
                    return None
                rev_indices = np.where(mask)[0]
            else:
                start_idx = zero_crossings[-2]
                end_idx = zero_crossings[-1]
                rev_indices = range(start_idx, end_idx)
            if len(rev_indices) < 20:
                return None
            rev_angles = angles_array[rev_indices]
            rev_timestamps = timestamps_array[rev_indices]
            accel1_array = np.array(list(self.accel1))
            accel2_array = np.array(list(self.accel2))
            rev_accel1_x = accel1_array[rev_indices, 0]
            rev_accel1_y = accel1_array[rev_indices, 1]
            rev_accel1_z = accel1_array[rev_indices, 2]
            rev_accel2_x = accel2_array[rev_indices, 0]
            rev_accel2_y = accel2_array[rev_indices, 1]
            rev_accel2_z = accel2_array[rev_indices, 2]
            if len(rev_timestamps) > 1:
                dt = (rev_timestamps[-1] - rev_timestamps[0]) / 1e6
                if dt > 0:
                    rotation_freq = 1.0 / dt
                    rpm = rotation_freq * 60
                    sample_rate = len(rev_timestamps) / dt
                else:
                    rotation_freq = 0
                    rpm = 0
                    sample_rate = 0
            else:
                rotation_freq = 0
                rpm = 0
                sample_rate = 0
            vibration_phase, vibration_amp, angle_grid, accel_interp = self.find_vibration_phase(
                rev_accel1_x, rev_angles
            )
            if len(rev_accel1_x) > 10 and sample_rate > 0:
                signal = rev_accel1_x - np.mean(rev_accel1_x)
                n = len(signal)
                window = np.hanning(n)
                yf = fft(signal * window)
                xf = fftfreq(n, 1/sample_rate)
                magnitudes = np.abs(yf[:n//2]) * 2 / np.sum(window)
                frequencies = xf[:n//2]
                if len(magnitudes) > 0:
                    min_height = np.max(magnitudes) * 0.1
                    peaks, properties = find_peaks(magnitudes, height=min_height)
                    if len(peaks) > 0:
                        valid_peaks = peaks[frequencies[peaks] > 0.5]
                        if len(valid_peaks) > 0:
                            main_freq_idx = valid_peaks[np.argmax(magnitudes[valid_peaks])]
                            main_freq = frequencies[main_freq_idx]
                            main_amp = magnitudes[main_freq_idx]
                            main_phase = np.angle(yf[main_freq_idx]) * 180 / np.pi % 360
                        else:
                            main_freq = 0
                            main_amp = 0
                            main_phase = 0
                    else:
                        main_freq = 0
                        main_amp = 0
                        main_phase = 0
                else:
                    main_freq = 0
                    main_amp = 0
                    main_phase = 0
            else:
                main_freq = 0
                main_amp = 0
                main_phase = 0
            return {
                'angles': rev_angles,
                'timestamps': rev_timestamps,
                'accel1_x': rev_accel1_x,
                'accel1_y': rev_accel1_y,
                'accel1_z': rev_accel1_z,
                'accel2_x': rev_accel2_x,
                'accel2_y': rev_accel2_y,
                'accel2_z': rev_accel2_z,
                'rotation_freq': rotation_freq,
                'rpm': rpm,
                'sample_rate': sample_rate,
                'main_freq': main_freq,
                'main_amp': main_amp,
                'main_phase': main_phase,
                'vibration_phase': vibration_phase,
                'vibration_amp': vibration_amp,
                'angle_grid': angle_grid,
                'accel_interp': accel_interp,
                'n_points': len(rev_angles)
            }
        except Exception as e:
            print(f"Ошибка в analyze_one_revolution: {e}")
            return None
    
    def update_plots(self, analysis_result):
        if analysis_result is None:
            return
        try:
            self.ax1.clear()
            self.ax2.clear()
            self.ax3.clear()
            self.ax4.clear()
            self.ax5.clear()
            self.ax5.axis('off')
            self.ax1.plot(analysis_result['angles'], analysis_result['accel1_x'], 
                         'r-', label='X (g)', linewidth=1.5, alpha=0.8)
            self.ax1.plot(analysis_result['angles'], analysis_result['accel1_y'], 
                         'g-', label='Y (g)', linewidth=1.5, alpha=0.8)
            self.ax1.plot(analysis_result['angles'], analysis_result['accel1_z'], 
                         'b-', label='Z (g)', linewidth=1.5, alpha=0.8)
            if len(analysis_result['angle_grid']) > 0:
                self.ax1.plot(analysis_result['angle_grid'], analysis_result['accel_interp'], 
                             'k--', label='Интерп.', linewidth=1, alpha=0.6)
            if analysis_result['vibration_phase'] > 0:
                self.ax1.axvline(x=analysis_result['vibration_phase'], color='red', 
                                linestyle='--', linewidth=1.5, alpha=0.7)
            self.ax1.set_xlabel('Угол поворота (°)')
            self.ax1.set_ylabel('Ускорение (g)')
            self.ax1.set_title(f'Ускорения (датчик 1) - {analysis_result["rpm"]:.0f} об/мин')
            self.ax1.legend(loc='upper right', fontsize=8)
            self.ax1.grid(True, alpha=0.3)
            self.ax2.plot(analysis_result['accel1_x'], analysis_result['accel1_y'], 
                         'b-', linewidth=0.5, alpha=0.7)
            if len(analysis_result['angles']) > 0:
                scatter = self.ax2.scatter(analysis_result['accel1_x'], 
                                          analysis_result['accel1_y'], 
                                          c=analysis_result['angles'], 
                                          cmap='hsv', s=10, alpha=0.6)
                plt.colorbar(scatter, ax=self.ax2, label='Угол (°)')
            self.ax2.set_xlabel('Ускорение X (g)')
            self.ax2.set_ylabel('Ускорение Y (g)')
            self.ax2.set_title('Фазовая диаграмма X-Y')
            self.ax2.grid(True, alpha=0.3)
            self.ax2.axis('equal')
            if analysis_result['sample_rate'] > 0 and len(analysis_result['accel1_x']) > 10:
                signal = analysis_result['accel1_x'] - np.mean(analysis_result['accel1_x'])
                n = len(signal)
                sample_rate = analysis_result['sample_rate']
                window = np.hanning(n)
                yf = fft(signal * window)
                xf = fftfreq(n, 1/sample_rate)
                magnitudes = np.abs(yf[:n//2]) * 2 / np.sum(window)
                frequencies = xf[:n//2]
                max_freq = min(5 * analysis_result['rotation_freq'], sample_rate/2)
                mask = frequencies <= max_freq
                self.ax3.plot(frequencies[mask], magnitudes[mask], 'b-', linewidth=1.5)
                if analysis_result['main_freq'] > 0:
                    self.ax3.axvline(x=analysis_result['main_freq'], color='red', 
                                    linestyle='--', linewidth=1.5, alpha=0.7,
                                    label=f'Основная: {analysis_result["main_freq"]:.1f} Гц')
                if analysis_result['rotation_freq'] > 0:
                    self.ax3.axvline(x=analysis_result['rotation_freq'], color='green', 
                                    linestyle=':', linewidth=1.5, alpha=0.7,
                                    label=f'Вращение: {analysis_result["rotation_freq"]:.1f} Гц')
                self.ax3.set_xlabel('Частота (Гц)')
                self.ax3.set_ylabel('Амплитуда (g)')
                self.ax3.set_title('Спектр вибрации')
                self.ax3.legend(loc='upper right', fontsize=8)
                self.ax3.grid(True, alpha=0.3)
                self.ax3.set_ylim(bottom=0)
            diff_x = analysis_result['accel1_x'] - analysis_result['accel2_x']
            diff_y = analysis_result['accel1_y'] - analysis_result['accel2_y']
            self.ax4.plot(analysis_result['angles'], diff_x, 'r-', 
                         label='ΔX', linewidth=1.5, alpha=0.8)
            self.ax4.plot(analysis_result['angles'], diff_y, 'g-', 
                         label='ΔY', linewidth=1.5, alpha=0.8)
            self.ax4.set_xlabel('Угол поворота (°)')
            self.ax4.set_ylabel('Разность ускорений (g)')
            self.ax4.set_title('Разность между датчиками 1 и 2')
            self.ax4.legend(loc='upper right', fontsize=8)
            self.ax4.grid(True, alpha=0.3)
            report_text = (
                f"Отчет анализа вибрации ({datetime.now().strftime('%H:%M:%S')})\n"
                f"Частота вращения: {analysis_result['rpm']:.0f} об/мин ({analysis_result['rotation_freq']:.2f} Гц)\n"
                f"Основная частота вибрации: {analysis_result['main_freq']:.2f} Гц (кратность: {analysis_result['main_freq']/analysis_result['rotation_freq']:.2f})\n"
                f"Амплитуда основной гармоники: {analysis_result['main_amp']:.4f} g\n"
                f"Фаза вибрации (макс): {analysis_result['vibration_phase']:.1f}°\n"
                f"Кол-во точек в обороте: {analysis_result['n_points']}\n"
                f"Частота дискретизации: {analysis_result['sample_rate']:.0f} Гц\n"
                f"Статистика: обработано {self.lines_processed} строк, ошибок: {self.lines_failed}"
            )
            self.ax5.text(0, 0.5, report_text, fontsize=9, 
                         verticalalignment='center',
                         bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.8))
            plt.tight_layout()
            plt.draw()
            plt.pause(0.001)
        except Exception as e:
            print(f"Ошибка при обновлении графиков: {e}")
    
    def read_serial_data(self):
        if not self.ser or not self.ser.in_waiting:
            return
        try:
            while self.ser.in_waiting > 0:
                line_bytes = self.ser.read_until(b'\n')
                if line_bytes:
                    try:
                        line = line_bytes.decode('utf-8', errors='ignore').strip()
                    except:
                        try:
                            line = line_bytes.decode('ascii', errors='ignore').strip()
                        except:
                            continue
                    data = self.parse_line(line)
                    if data is None:
                        continue
                    self.timestamps.append(data['timestamp'])
                    self.accel1.append(data['accel1'])
                    self.accel2.append(data['accel2'])
                    self.angles.append(data['angle'])
        except Exception as e:
            print(f"Ошибка чтения из Serial: {e}")
    
    def run(self):
        if self.ser is None:
            print("Нет подключения к Serial!")
            return
        print("Запуск анализа вибраций...")
        print("Ожидание данных...")
        try:
            while True:
                self.read_serial_data()
                current_time = time.time()
                if current_time - self.last_update >= self.update_interval:
                    if len(self.angles) >= 100:
                        analysis_result = self.analyze_one_revolution()
                        if analysis_result:
                            self.update_plots(analysis_result)
                            if int(current_time) % 5 == 0:
                                print(f"\n[{datetime.now().strftime('%H:%M:%S')}] "
                                      f"RPM: {analysis_result['rpm']:.0f}, "
                                      f"Фаза: {analysis_result['vibration_phase']:.1f}°, "
                                      f"Амплитуда: {analysis_result['main_amp']:.4f}g, "
                                      f"Буфер: {len(self.angles)} точек")
                    self.last_update = current_time
                time.sleep(0.001)
        except KeyboardInterrupt:
            print("\nОстановка анализатора...")
        finally:
            if self.ser:
                self.ser.close()
            plt.close('all')
            print("Завершено.")
            print(f"Итог: обработано {self.lines_processed} строк, ошибок: {self.lines_failed}")

def main():
    PORT = SerialPortFinder.find_arduino_port()
    BAUD_RATE = 2000000
    UPDATE_INTERVAL = 0.5
    print("=== Анализатор вибраций для балансировочного стенда ===")
    print(f"Порт: {PORT}, скорость: {BAUD_RATE}")
    print("Для выхода нажмите Ctrl+C\n")
    analyzer = VibrationAnalyzer(
        port=PORT,
        baudrate=BAUD_RATE,
        update_interval=UPDATE_INTERVAL
    )
    analyzer.run()

if __name__ == "__main__":
    main()
