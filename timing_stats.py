#!/usr/bin/env python3
"""
timing_stats.py

Lee el CSV volcado automáticamente por pi_sensors_publisher.cpp
(ver patches/ekf_timing_instrumentation.md) con las 10.000 muestras de
predict_us, y calcula las métricas de la tabla tab:timing_results.

Uso:
    python3 timing_stats.py predict_timing.csv
"""
import argparse
import csv
import statistics as st


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv_path')
    args = ap.parse_args()

    samples = []
    with open(args.csv_path) as f:
        reader = csv.reader(f)
        header = next(reader, None)
        for row in reader:
            if not row:
                continue
            samples.append(float(row[0]))

    if not samples:
        raise SystemExit('CSV vacío o formato inesperado')

    mean = st.mean(samples)
    std = st.stdev(samples) if len(samples) > 1 else 0.0
    mx = max(samples)
    n_over = sum(1 for s in samples if s > 1000.0)
    frac_over = 100.0 * n_over / len(samples)

    print(f'N muestras           : {len(samples)}')
    print(f'Media (us)            : {mean:.2f}')
    print(f'Desv. típica (us)     : {std:.2f}')
    print(f'Máximo (us)           : {mx:.2f}')
    print(f'Llamadas > 1000 us    : {n_over} ({frac_over:.3f} %)')

    table = '\n'.join([
        r'\begin{table}[htbp]',
        r'\centering',
        r'\caption{Prediction-step execution time over 10{,}000 calls, stationary robot}',
        r'\label{tab:timing_results}',
        r'\begin{tabular}{@{}lc@{}}',
        r'\toprule',
        r'\textbf{Metric} & \textbf{Value ($\mu\text{s}$)} \\ \midrule',
        f'Mean & {mean:.2f} \\\\',
        f'Standard deviation & {std:.2f} \\\\',
        f'Maximum & {mx:.2f} \\\\',
        f'Calls exceeding $1000\\,\\mu\\text{{s}}$ & {n_over} ({frac_over:.3f}\\%) \\\\ \\bottomrule',
        r'\end{tabular}',
        r'\end{table}',
    ])
    out_path = args.csv_path.rsplit('.', 1)[0] + '_table.tex'
    with open(out_path, 'w') as f:
        f.write(table)
    print(f'\nTabla LaTeX guardada en: {out_path}')


if __name__ == '__main__':
    main()
