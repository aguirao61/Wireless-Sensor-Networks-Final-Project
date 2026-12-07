import os
import re
import matplotlib.pyplot as plt

# Diccionario con las mediciones proporcionadas
files_data = {
    "meassure_1.txt": "Medición Estática (Still)",
    "meassure_2.txt": "Caída de Espaldas",
    "meassure_3.txt": "Caída Lado Izquierdo",
    "meassure_4.txt": "Caída Lado Derecho",
    "meassure_5.txt": "Saltos Verticales",
    "meassure_6.txt": "Tropiezo Hacia Delante",
    "meassure_7.txt": "Caída Hacia Delante con Tropiezo",
    "meassure_8.txt": "Sentadillas",
}


def parse_imu_file(filepath):
    """Extrae las muestras de acelerómetro y giroscopio de un archivo de log."""
    samples = []
    accel_values = []
    gyro_values = []

    pattern = re.compile(
        r"Sample number (\d+):\s+accel\s+=\s+([\d.]+)\s+gyro\s+=\s+([\d.]+)"
    )

    with open(filepath, "r", encoding="utf-8") as f:
        for line in f:
            match = pattern.search(line)
            if match:
                samples.append(int(match.group(1)))
                accel_values.append(float(match.group(2)))
                gyro_values.append(float(match.group(3)))

    return samples, accel_values, gyro_values


def plot_single_file(filename, title):
    """Grafica una única medición en dos subplots (Acelerómetro y Giroscopio)."""
    if not os.path.exists(filename):
        print(f"El archivo {filename} no existe en el directorio.")
        return

    samples, accel, gyro = parse_imu_file(filename)

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
    fig.suptitle(f"{title} ({filename})", fontsize=14, fontweight="bold")

    # Gráfica del Acelerómetro
    ax1.plot(samples, accel, color="b", linewidth=1.5, label="Acelerómetro (g)")
    ax1.set_ylabel("Aceleración [g]")
    ax1.grid(True, linestyle="--", alpha=0.6)
    ax1.legend(loc="upper left")

    # Gráfica del Giroscopio
    ax2.plot(samples, gyro, color="r", linewidth=1.5, label="Giroscopio (deg/s)")
    ax2.set_xlabel("Número de Muestra (Sample)")
    ax2.set_ylabel("Velocidad Angular [deg/s]")
    ax2.grid(True, linestyle="--", alpha=0.6)
    ax2.legend(loc="upper left")

    plt.tight_layout()
    plt.show()


def plot_comparative_grid(files_dict):
    """Grafica todas las mediciones juntas en una cuadrícula comparativa."""
    fig, axes = plt.subplots(
        len(files_dict), 2, figsize=(14, 2 * len(files_dict)), sharex=True
    )
    fig.suptitle(
        "Comparativa General: Detección de Caídas vs Movimientos Cotidianos",
        fontsize=16,
        fontweight="bold",
    )

    for i, (filename, label) in enumerate(files_dict.items()):
        if os.path.exists(filename):
            samples, accel, gyro = parse_imu_file(filename)
        else:
            samples, accel, gyro = [], [], []

        # Subplot Acelerómetro (Columna 0)
        ax_acc = axes[i, 0]
        ax_acc.plot(samples, accel, color="tab:blue", label="Accel")
        ax_acc.set_ylabel(f"{label}\n[g]", fontsize=9)
        ax_acc.grid(True, linestyle=":", alpha=0.6)
        if i == 0:
            ax_acc.set_title("Módulo del Acelerómetro (g)")

        # Subplot Giroscopio (Columna 1)
        ax_gyr = axes[i, 1]
        ax_gyr.plot(samples, gyro, color="tab:red", label="Gyro")
        ax_gyr.set_ylabel("[deg/s]", fontsize=9)
        ax_gyr.grid(True, linestyle=":", alpha=0.6)
        if i == 0:
            ax_gyr.set_title("Módulo del Giroscopio (deg/s)")

    axes[-1, 0].set_xlabel("Número de Muestra")
    axes[-1, 1].set_xlabel("Número de Muestra")

    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    # 1. Graficar una medición individual (puedes cambiar el nombre del archivo)
    plot_single_file("meassure_8.txt", files_data["meassure_8.txt"])

    # 2. Descomenta la siguiente línea para ver la comparativa de todos los archivos:
    # plot_comparative_grid(files_data)