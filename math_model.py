import csv
import pathlib
import numpy as np

# Параметры самолета и атмосферы на высоте 10 000 м
h0 = 10000.0        # высота полета, м
V0 = 255.0          # начальная скорость, м/с
m0 = 10600.0        # начальная масса самолета, кг
mdot = 1.1          # расход топлива, кг/с
rho = 0.265         # плотность воздуха, кг/м^3
S = 19.0            # площадь крыла, м^2
Cd = 0.05           # коэффициент аэродинамического сопротивления
a_sound = 300.0     # скорость звука на высоте 10 км, м/с
dt_default = 0.01   # шаг интегрирования метода Эйлера, с

# Коэффициент сопротивления: 0.5 * 0.265 * 19 * 0.05 = 0.125875
k_drag = 0.5 * rho * S * Cd

# Экспериментальные значения суммарной тяги 2 двигателей Whiplash из KSP
t_points = [0.0, 5.0, 10.0, 15.0, 20.0]
thrust_points = [17000.0, 209000.0, 356000.0, 520000.0, 600000.0]


def get_thrust(t):
    # линейная интерполяция тяги двигателей
    return float(np.interp(t, t_points, thrust_points))


def get_drag(v):
    # сила аэродинамического сопротивления D(V) = 0.125875 * V^2
    return k_drag * (v ** 2)


def solve_model(t_end=20.0, dt=dt_default):
    # Численное решение явным методом Эйлера с шагом dt = 0.01 с
    steps = int(round(t_end / dt))
    t_arr = np.zeros(steps + 1)
    v_arr = np.zeros(steps + 1)
    m_arr = np.zeros(steps + 1)
    thrust_arr = np.zeros(steps + 1)
    drag_arr = np.zeros(steps + 1)

    v_arr[0] = V0
    m_arr[0] = m0
    thrust_arr[0] = get_thrust(0.0)
    drag_arr[0] = get_drag(V0)

    for i in range(steps):
        t_i = i * dt
        v_i = v_arr[i]
        m_i = m_arr[i]
        th_i = get_thrust(t_i)
        dr_i = get_drag(v_i)

        accel = (th_i - dr_i) / m_i
        v_arr[i + 1] = v_i + accel * dt
        m_arr[i + 1] = m_i - mdot * dt
        t_arr[i + 1] = (i + 1) * dt
        thrust_arr[i + 1] = get_thrust(t_arr[i + 1])
        drag_arr[i + 1] = get_drag(v_arr[i + 1])

    mach_arr = v_arr / a_sound
    return t_arr, v_arr, mach_arr, m_arr, thrust_arr, drag_arr


if __name__ == "__main__":
    t_arr, v_arr, mach_arr, m_arr, thrust_arr, drag_arr = solve_model(20.0, 0.01)

    mach1_time = None
    for i in range(len(t_arr)):
        if mach_arr[i] >= 1.0:
            mach1_time = t_arr[i]
            break

    data_dir = pathlib.Path(__file__).parent / "data"
    data_dir.mkdir(exist_ok=True)
    results_path = data_dir / "model_results.csv"
    with open(results_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["Time", "Velocity", "Mach", "Mass", "Thrust", "Drag"])
        # сохраняем с шагом 0.05 с для компактности таблицы
        for i in range(0, len(t_arr), 5):
            writer.writerow([
                round(t_arr[i], 2),
                round(v_arr[i], 2),
                round(mach_arr[i], 4),
                round(m_arr[i], 2),
                round(thrust_arr[i], 1),
                round(drag_arr[i], 1),
            ])

    print(f"Коэффициент сопротивления: {k_drag:.6f}")
    print(f"Начальная скорость: {V0} м/с (M = {V0 / a_sound:.2f}), масса: {m0} кг")
    print(f"Достижение M = 1 (300 м/с): t = {mach1_time:.2f} с")
    print(f"Скорость на 20 с (метод Эйлера, dt=0.01): {v_arr[-1]:.2f} м/с (M = {mach_arr[-1]:.2f})")
    print(f"Масса на 20 с: {m_arr[-1]:.2f} кг")
    print(f"Результаты сохранены: {results_path}")
