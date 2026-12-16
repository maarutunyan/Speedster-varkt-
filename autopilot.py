import krpc
import time
import csv
import math
import pathlib

# Настройки полета под мат. модель
TARGET_ALT = 10000.0   # рабочая высота разгона, м
START_SPEED = 255.0    # скорость начала замера на 10 км, м/с
DASH_TIME = 25.0       # длительность замера разгона, с


def clamp(val, low, high):
    return max(low, min(high, val))


conn = krpc.connect(name="Speedster Autopilot")
sc = conn.space_center

if "space_center" in str(conn.krpc.game_scene):
    print("Выводим самолет Speedster из ангара на ВПП...")
    sc.launch_vessel_from_sph("Speedster")
    while "flight" not in str(conn.krpc.game_scene):
        time.sleep(0.5)
    time.sleep(4)

vessel = sc.active_vessel

body_ref = vessel.orbit.body.reference_frame
surf_ref = vessel.surface_reference_frame

flight_body = vessel.flight(body_ref)
flight_surf = vessel.flight(surf_ref)

data_dir = pathlib.Path(__file__).parent.joinpath("data")
data_dir.mkdir(exist_ok=True)
full_csv = data_dir.joinpath("ksp_full_flight.csv")
dash_csv = data_dir.joinpath("ksp_dash_10km.csv")

headers = [
    "Time", "Phase", "Altitude", "Speed", "SpeedOfSound", "Mach",
    "VerticalSpeed", "Thrust", "Drag", "AirDensity", "Mass", "Pitch", "Throttle"
]

# На разбеге включаем штатный SAS (самолет на стойках уже стоит с углом +8 град)
HEADING = round(flight_surf.heading, 1)
ap = vessel.auto_pilot
ap.engaged = False

vessel.control.rcs = False
vessel.control.brakes = True
vessel.control.gear = True
vessel.control.pitch = 0.0
vessel.control.roll = 0.0
vessel.control.yaw = 0.0
vessel.control.sas = True
vessel.control.throttle = 1.0

print(f"Самолет на ВПП: масса = {vessel.mass:.0f} кг, стояночный тангаж = {flight_surf.pitch:.1f} град, курс = {HEADING} град")
print("3...")
time.sleep(1)
print("2...")
time.sleep(1)
print("1...")
time.sleep(1)
print("Старт двигателей!")

if not any(eng.active for eng in vessel.parts.engines):
    vessel.control.activate_next_stage()

start_ut = sc.ut
phase = 1  # 1 - взлет на SAS, 2 - набор 10 км, 3 - выравнивание, 4 - разгон на сверхзвук
brakes_off = False
trim_start = 0.0
dash_start = 0.0
mach1_done = False
step_idx = 0

with open(full_csv, "w", newline="", encoding="utf-8") as f1, \
     open(dash_csv, "w", newline="", encoding="utf-8") as f2:

    w_full = csv.writer(f1)
    w_dash = csv.writer(f2)
    w_full.writerow(headers)
    w_dash.writerow(headers)

    while True:
        ut = sc.ut
        t_all = ut - start_ut
        step_idx += 1

        alt = flight_body.mean_altitude
        surf_alt = flight_body.surface_altitude
        speed = flight_body.speed
        v_vert = flight_body.vertical_speed
        mach = flight_body.mach
        sound = flight_body.speed_of_sound
        rho = flight_body.atmosphere_density
        dx, dy, dz = flight_body.drag
        drag = math.sqrt(dx ** 2 + dy ** 2 + dz ** 2)

        thrust = vessel.thrust
        mass = vessel.mass
        fuel = vessel.resources.amount("LiquidFuel")
        pitch = flight_surf.pitch

        # Фаза 1: плавный разбег на SAS и отрыв от ВПП
        if phase == 1:
            if not brakes_off and (thrust > 80000 or t_all > 4.5):
                vessel.control.brakes = False
                brakes_off = True
                print(f"[{t_all:5.1f} с] Тормоза отпущены (тяга {thrust / 1000:.0f} кН), разбег по ВПП...")

            if speed > 75 and surf_alt < 15:
                vessel.control.pitch = 0.25
            else:
                vessel.control.pitch = 0.0

            if surf_alt > 40 and v_vert > 3:
                vessel.control.pitch = 0.0
                vessel.control.gear = False
                vessel.control.sas = False

                ap.reference_frame = surf_ref
                ap.target_roll = 0
                ap.target_pitch_and_heading(18.0, HEADING)
                ap.engaged = True

                phase = 2
                print(f"[{t_all:5.1f} с] Отрыв (V = {speed:.1f} м/с)! Шасси убраны, набор высоты 10 000 м...")

        # Фаза 2: подъем до 10 000 м на дозвуковой скорости
        elif phase == 2:
            ap.target_roll = 0
            # полный газ, но стараемся не выходить на сверхзвук слишком рано
            vessel.control.throttle = clamp(1.0 - 8.0 * (mach - 0.85), 0.35, 1.0)

            # если скорость падает, опускаем нос, если растет - поднимаем
            if alt < 8500:
                target_pitch = clamp(20.0 + 0.2 * (speed - 250.0), 8.0, 32.0)
            else:
                k = clamp((alt - 8500.0) / 1500.0, 0.0, 1.0)
                target_pitch = 20.0 * (1.0 - k) + 3.0 * k
            ap.target_pitch_and_heading(target_pitch, HEADING)

            if t_all > 240:
                print("Слишком долгий набор высоты, останавливаем полет.")
                break

            if step_idx % 50 == 0:
                print(f"[{t_all:5.1f} с] Набор: h = {alt:.0f} м, V = {speed:.1f} м/с, M = {mach:.2f}")

            if alt >= TARGET_ALT - 150:
                phase = 3
                trim_start = ut
                print(f"[{t_all:5.1f} с] Вышли на эшелон {alt:.0f} м, выравниваем под V0 = {START_SPEED:.0f} м/с...")

        # Фаза 3: выравнивание на 10 км и сброс скорости до V0 = 255 м/с (дозвук)
        elif phase == 3:
            ap.target_roll = 0
            # на малой скорости нужен больший угол атаки для удержания 10 км
            trim_base = clamp(2.0 + 0.03 * (380.0 - speed), 2.0, 8.5)
            cmd_pitch = clamp(trim_base + 0.025 * (TARGET_ALT - alt) - 0.22 * v_vert, -2.0, 12.0)
            ap.target_pitch_and_heading(cmd_pitch, HEADING)

            if speed > START_SPEED + 2.0:
                # убираем газ в ноль, чтобы плавно замедлиться в горизонте до 255 м/с
                vessel.control.throttle = 0.0
            else:
                vessel.control.throttle = clamp(0.45 + 0.04 * (START_SPEED - speed), 0.0, 0.85)

            if step_idx % 30 == 0:
                print(f"[{t_all:5.1f} с] Выравнивание: h = {alt:.0f} м, V = {speed:.1f} м/с, M = {mach:.2f}")

            level_ok = abs(alt - TARGET_ALT) < 350 and abs(v_vert) < 15
            speed_ok = abs(speed - START_SPEED) <= 4.0
            if (level_ok and speed_ok) or (ut - trim_start > 60.0):
                phase = 4
                dash_start = ut
                vessel.control.throttle = 1.0
                print(f"[{t_all:5.1f} с] Старт замера разгона (t = 0): V0 = {speed:.1f} м/с, h = {alt:.0f} м, M = {mach:.3f}, тяга = {thrust / 1000:.1f} кН, m = {mass:.1f} кг")

        # Фаза 4: горизонтальный разгон на полном газу и запись данных
        elif phase == 4:
            vessel.control.throttle = 1.0
            ap.target_roll = 0
            base_pitch = clamp(1.2 + 0.028 * max(0.0, 380.0 - speed), 1.0, 7.5)
            cmd_pitch = clamp(base_pitch + 0.025 * (TARGET_ALT - alt) - 0.20 * v_vert, -2.5, 11.0)
            ap.target_pitch_and_heading(cmd_pitch, HEADING)

            t_dash = ut - dash_start

            if not mach1_done and mach >= 1.0:
                mach1_done = True
                print(f">>> Звуковой барьер пройден! t = {t_dash:.2f} с, V = {speed:.1f} м/с (a = {sound:.1f} м/с), M = {mach:.3f}, h = {alt:.0f} м <<<")

            w_dash.writerow([
                round(t_dash, 2), phase, round(alt, 1), round(speed, 2),
                round(sound, 2), round(mach, 4), round(v_vert, 2),
                round(thrust, 1), round(drag, 1), round(rho, 5),
                round(mass, 2), round(pitch, 2), round(vessel.control.throttle, 2)
            ])

            if step_idx % 25 == 0:
                print(f"[разгон {t_dash:4.1f} с] V = {speed:.1f} м/с, M = {mach:.2f}, тяга = {thrust / 1000:.0f} кН, h = {alt:.0f} м")

            if t_dash >= DASH_TIME or fuel < 3.0:
                vessel.control.throttle = 0.35
                print(f"Разгон завершен на t = {t_dash:.1f} с: V = {speed:.1f} м/с, M = {mach:.2f}, масса = {mass:.1f} кг")
                break

        w_full.writerow([
            round(t_all, 2), phase, round(alt, 1), round(speed, 2),
            round(sound, 2), round(mach, 4), round(v_vert, 2),
            round(thrust, 1), round(drag, 1), round(rho, 5),
            round(mass, 2), round(pitch, 2), round(vessel.control.throttle, 2)
        ])

        if step_idx % 20 == 0:
            f1.flush()
            f2.flush()

        if fuel < 0.5:
            vessel.control.throttle = 0.0
            print("Топливо закончилось.")
            break

        time.sleep(0.1)

print("Данные сохранены в папку data/")
