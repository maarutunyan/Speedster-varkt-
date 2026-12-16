import csv
import pathlib
import numpy as np
import matplotlib.pyplot as plt

from math_model import solve_model, a_sound, t_points, thrust_points


def read_ksp_csv(path):
    if not path.exists():
        return None
    t, alt, speed, mach, thrust, drag, mass = [], [], [], [], [], [], []
    with open(path, "r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            t.append(float(row["Time"]))
            alt.append(float(row["Altitude"]))
            speed.append(float(row["Speed"]))
            mach.append(float(row["Mach"]))
            thrust.append(float(row["Thrust"]))
            drag.append(float(row["Drag"]))
            mass.append(float(row["Mass"]))
    if len(t) < 5:
        return None
    t = np.array(t) - t[0]
    return {
        "time": t,
        "alt": np.array(alt),
        "speed": np.array(speed),
        "mach": np.array(mach),
        "thrust": np.array(thrust),
        "drag": np.array(drag),
        "mass": np.array(mass),
    }


def main():
    base_dir = pathlib.Path(__file__).parent
    plots_dir = base_dir.joinpath("plots")
    plots_dir.mkdir(exist_ok=True)

    # 1. Графики математической модели (метод Эйлера, dt = 0.01 с, 0..20 с)
    t_m, v_m, mach_m, m_m, th_m, dr_m = solve_model(20.0, 0.01)

    plt.figure(figsize=(13, 9))

    plt.subplot(2, 2, 1)
    plt.plot(t_m, v_m, "b-", linewidth=2, label="Мат. модель (метод Эйлера)")
    plt.axhline(a_sound, color="r", linestyle="--", label="Скорость звука (300 м/с)")
    plt.xlabel("Время, с")
    plt.ylabel("Скорость, м/с")
    plt.title("Скорость самолета V(t)")
    plt.grid(True, alpha=0.3)
    plt.legend()

    plt.subplot(2, 2, 2)
    plt.plot(t_m, mach_m, "m-", linewidth=2, label="Число Маха M(t)")
    plt.axhline(1.0, color="r", linestyle="--", label="M = 1 (звуковой барьер)")
    plt.xlabel("Время, с")
    plt.ylabel("Число Маха")
    plt.title("Число Маха от времени")
    plt.grid(True, alpha=0.3)
    plt.legend()

    plt.subplot(2, 2, 3)
    plt.plot(t_m, th_m / 1000.0, "g-", linewidth=2, label="Тяга T(t)")
    plt.plot(t_points, np.array(thrust_points) / 1000.0, "go", label="Точки из KSP")
    plt.plot(t_m, dr_m / 1000.0, "r-", linewidth=2, label="Сопротивление D(t)")
    plt.xlabel("Время, с")
    plt.ylabel("Сила, кН")
    plt.title("Тяга двигателей и сопротивление воздуха")
    plt.grid(True, alpha=0.3)
    plt.legend()

    plt.subplot(2, 2, 4)
    plt.plot(t_m, m_m, color="darkorange", linewidth=2, label="Масса m(t) = 10600 - 1.1*t")
    plt.xlabel("Время, с")
    plt.ylabel("Масса, кг")
    plt.title("Масса самолета от времени")
    plt.grid(True, alpha=0.3)
    plt.legend()

    plt.tight_layout()
    model_png = plots_dir.joinpath("math_model_graphs.png")
    plt.savefig(model_png, dpi=250)
    plt.close()
    print(f"Сохранен график модели: {model_png}")

    # 2. Сравнение мат. модели и данных автопилота из KSP
    ksp = read_ksp_csv(base_dir.joinpath("data", "ksp_dash_10km.csv"))
    if ksp is not None:
        t_end = 20.0
        t_m2, v_m2, mach_m2, m_m2, th_m2, dr_m2 = solve_model(t_end, 0.01)

        mask = ksp["time"] <= t_end
        t_k = ksp["time"][mask]
        v_k = ksp["speed"][mask]
        mach_k = ksp["mach"][mask]
        th_k = ksp["thrust"][mask]
        dr_k = ksp["drag"][mask]
        m_k = ksp["mass"][mask]

        # Относительная погрешность скорости: |V_мод - V_KSP| / V_KSP * 100%
        v_interp = np.interp(t_k, t_m2, v_m2)
        eps_arr = np.abs(v_interp - v_k) / v_k * 100.0
        rel_err = float(np.mean(eps_arr))
        end_err = float(abs(v_m2[-1] - v_k[-1]) / v_k[-1] * 100.0)
        print(f"Средняя относительная погрешность скорости (0..20 с): {rel_err:.2f}%")
        print(f"Погрешность в конце (t = 20 с): {end_err:.2f}% (модель {v_m2[-1]:.1f} м/с, KSP {v_k[-1]:.1f} м/с)")

        plt.figure(figsize=(13, 9))

        plt.subplot(2, 2, 1)
        plt.plot(t_m2, v_m2, "b-", linewidth=2, label="Мат. модель")
        plt.plot(t_k, v_k, "r--", linewidth=2, label="KSP")
        plt.axhline(a_sound, color="gray", linestyle=":", label="Скорость звука (300 м/с)")
        plt.xlabel("Время, с")
        plt.ylabel("Скорость, м/с")
        plt.title("Сравнение скорости V(t)")
        plt.grid(True, alpha=0.3)
        plt.legend()

        plt.subplot(2, 2, 2)
        plt.plot(t_m2, mach_m2, "b-", linewidth=2, label="Мат. модель")
        plt.plot(t_k, mach_k, "r--", linewidth=2, label="KSP")
        plt.axhline(1.0, color="gray", linestyle=":", label="M = 1 (звуковой барьер)")
        plt.xlabel("Время, с")
        plt.ylabel("Число Маха")
        plt.title("Сравнение числа Маха M(t)")
        plt.grid(True, alpha=0.3)
        plt.legend()

        plt.subplot(2, 2, 3)
        plt.plot(t_m2, th_m2 / 1000.0, "b-", linewidth=2, label="Тяга (модель)")
        plt.plot(t_k, th_k / 1000.0, "r--", linewidth=2, label="Тяга (KSP)")
        plt.plot(t_m2, dr_m2 / 1000.0, "g-", linewidth=1.8, label="Сопротивление (модель)")
        plt.plot(t_k, dr_k / 1000.0, "m--", linewidth=1.8, label="Сопротивление (KSP)")
        plt.xlabel("Время, с")
        plt.ylabel("Сила, кН")
        plt.title("Сравнение тяги и сопротивления")
        plt.grid(True, alpha=0.3)
        plt.legend()

        plt.subplot(2, 2, 4)
        plt.plot(t_m2, m_m2, "b-", linewidth=2, label="Мат. модель (m0 = 10 600 кг)")
        plt.plot(t_k, m_k, "r--", linewidth=2, label="KSP (на высоте 10 км)")
        plt.ylim(8500, 11500)
        plt.xlabel("Время, с")
        plt.ylabel("Масса, кг")
        plt.title("Сравнение массы самолета m(t)")
        plt.grid(True, alpha=0.3)
        plt.legend()

        plt.tight_layout()
        comp_png = plots_dir.joinpath("model_vs_ksp.png")
        plt.savefig(comp_png, dpi=250)
        plt.close()
        print(f"Сохранен график сравнения с KSP: {comp_png}")


if __name__ == "__main__":
    main()
