import glob
import io
import os
import matplotlib.pyplot as plt
import pandas as pd


def load_imu_csv(filepath):
    """Lee el archivo CSV filtrando únicamente las líneas válidas que comienzan por 'DATA,'."""
    valid_lines = []

    with open(filepath, "r", encoding="utf-8", errors="ignore") as f:
        for line in f:
            line_str = line.strip()
            if line_str.startswith("DATA,"):
                valid_lines.append(line_str)

    if not valid_lines:
        print(f"⚠️ No se encontraron datos válidos en {filepath}")
        return None

    # Nombres de columnas según el formato impreso en C:
    # DATA,sample,accel_raw,gyro_raw,accel_mean,gyro_mean,accel_jump,gyro_jump,state,fall_evt,still_evt
    headers = [
        "prefix",
        "sample",
        "accel_raw",
        "gyro_raw",
        "accel_mean",
        "gyro_mean",
        "accel_jump",
        "gyro_jump",
        "state",
        "fall_evt",
        "still_evt",
    ]

    # Cargar las líneas válidas usando pandas
    data_stream = io.StringIO("\n".join(valid_lines))
    df = pd.read_csv(data_stream, header=None, names=headers)

    return df


def plot_fall_analysis(df, filename):
    """Genera las gráficas de acelerómetro, giroscopio y eventos de detección."""
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 7), sharex=True)
    fig.suptitle(
        f"Análisis de Detección de Caídas: {filename}",
        fontsize=14,
        fontweight="bold",
    )

    x = df["sample"]

    # --- SUBPLOT 1: ACELERÓMETRO ---
    ax1.plot(
        x,
        df["accel_raw"],
        label="Accel Raw [g]",
        color="tab:blue",
        alpha=0.6,
        linewidth=1,
    )
    ax1.plot(
        x,
        df["accel_mean"],
        label="Accel Mean (35)",
        color="navy",
        linewidth=1.8,
    )
    ax1.plot(
        x,
        df["accel_jump"],
        label="Accel Jump (ΔMean)",
        color="tab:purple",
        linestyle=":",
        linewidth=1.2,
    )
    ax1.set_ylabel("Aceleración [g]")
    ax1.grid(True, linestyle="--", alpha=0.5)
    ax1.legend(loc="upper left")

    # --- SUBPLOT 2: GIROSCAPIO ---
    ax2.plot(
        x,
        df["gyro_raw"],
        label="Gyro Raw [deg/s]",
        color="tab:red",
        alpha=0.6,
        linewidth=1,
    )
    ax2.plot(
        x,
        df["gyro_mean"],
        label="Gyro Mean (35)",
        color="darkred",
        linewidth=1.8,
    )
    ax2.plot(
        x,
        df["gyro_jump"],
        label="Gyro Jump (ΔMean)",
        color="orange",
        linestyle=":",
        linewidth=1.2,
    )
    ax2.set_xlabel("Número de Muestra (Sample Index)")
    ax2.set_ylabel("Velocidad Angular [deg/s]")
    ax2.grid(True, linestyle="--", alpha=0.5)
    ax2.legend(loc="upper left")

    # --- MARCADORES DE EVENTOS DE CAÍDA ---
    fall_samples = df[df["fall_evt"] == 1]["sample"]
    still_samples = df[df["still_evt"] == 1]["sample"]

    # Línea vertical para ALERTA 1: Caída / Salto brusco
    for idx, s in enumerate(fall_samples):
        label = "🚨 Evento Caída (Alerta 1)" if idx == 0 else ""
        ax1.axvline(
            x=s, color="red", linestyle="--", linewidth=2, label=label
        )
        ax2.axvline(x=s, color="red", linestyle="--", linewidth=2)

    # Línea vertical para ALERTA 2: Inmovilidad post-caída
    for idx, s in enumerate(still_samples):
        label = "⚠️ Inmovilidad (Alerta 2)" if idx == 0 else ""
        ax1.axvline(
            x=s, color="darkorange", linestyle="--", linewidth=2, label=label
        )
        ax2.axvline(x=s, color="darkorange", linestyle="--", linewidth=2)

    # Re-actualizar leyendas para incluir las líneas de evento si existen
    ax1.legend(loc="upper left")

    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    # Buscar todos los archivos CSV en el directorio actual
    csv_files = sorted(glob.glob("datos_imu*.csv"))

    if not csv_files:
        print("No se encontraron archivos datos_imu*.csv en esta carpeta.")
    else:
        print(f"Se encontraron {len(csv_files)} archivos de datos.")

        # Procesar y mostrar cada archivo encontrado
        for file_path in csv_files:
            print(f"Graficando {file_path}...")
            df_imu = load_imu_csv(file_path)

            if df_imu is not None:
                plot_fall_analysis(df_imu, os.path.basename(file_path))