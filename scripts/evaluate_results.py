import csv
import statistics
from pathlib import Path

import matplotlib

matplotlib.use('Agg')

import matplotlib.pyplot as plt


ROOT = Path.home() / 'smartshield_ws'
RESULTS = ROOT / 'results'
SUMMARY = RESULTS / 'summary.csv'
DIAGRAMS = RESULTS / 'diagrams'

SCENARIOS = ['ideal', 'moderate', 'high']
MODES = ['baseline', 'risk_aware']

LABELS = {
    'ideal': 'Ideális',
    'moderate': 'Enyhe bizonytalanság',
    'high': 'Erős bizonytalanság'
}


def read_results():

    with SUMMARY.open(
        encoding='utf-8',
        newline=''
    ) as f:
        return list(csv.DictReader(f))


def get_group(rows, scenario, mode):

    return [
        row for row in rows
        if row['scenario'] == scenario
        and row['mode'] == mode
    ]


def numeric_values(rows, field):

    values = []

    for row in rows:
        try:
            values.append(
                float(row[field])
            )
        except (ValueError, TypeError, KeyError):
            continue

    return values


def average(rows, field):

    values = numeric_values(rows, field)

    return (
        statistics.mean(values)
        if values else None
    )


def success_rate(rows):

    if not rows:
        return None

    return (
        100.0 * sum(
            row['success'] == '1'
            for row in rows
        ) / len(rows)
    )


def plot_comparison(
    rows,
    field,
    title,
    ylabel,
    filename,
    successful_only=False
):

    fig, ax = plt.subplots(figsize=(10, 5))

    width = 0.35

    for index, mode in enumerate(MODES):

        positions = []
        values = []

        for i, scenario in enumerate(SCENARIOS):

            group = get_group(
                rows, scenario, mode
            )

            if successful_only:
                group = [
                    row for row in group
                    if row['success'] == '1'
                ]

            if field == 'success':
                value = success_rate(group)
            else:
                value = average(group, field)

            position = i + (
                index - 0.5
            ) * width

            if value is not None:
                positions.append(position)
                values.append(value)

            else:
                ax.text(
                    position, 0,
                    'N/A',
                    ha='center',
                    fontsize=9
                )

        bars = ax.bar(
            positions,
            values,
            width=width,
            label=(
                'Referencia'
                if mode == 'baseline'
                else 'SmartShield'
            )
        )

        ax.bar_label(
            bars,
            fmt='%.2f',
            padding=3
        )

    ax.set_xticks(range(len(SCENARIOS)))
    ax.set_xticklabels([
        LABELS[s] for s in SCENARIOS
    ])

    ax.set_title(title)
    ax.set_ylabel(ylabel)
    ax.grid(axis='y', alpha=0.3)
    ax.legend()

    fig.tight_layout()

    fig.savefig(
        DIAGRAMS / filename,
        dpi=180
    )

    plt.close(fig)


def create_group_summary(rows):

    output = []

    for scenario in SCENARIOS:

        for mode in MODES:

            group = get_group(
                rows, scenario, mode
            )

            if not group:
                continue

            successful = [
                row for row in group
                if row['success'] == '1'
            ]

            output.append({
                'scenario': scenario,
                'mode': mode,
                'runs': len(group),
                'successful_runs': len(successful),
                'success_rate_pct': success_rate(group),
                'mean_success_duration_s': average(
                    successful, 'duration_s'
                ),
                'mean_success_path_m': average(
                    successful, 'path_length_m'
                ),
                'mean_speed_mps': average(
                    group, 'average_speed_mps'
                ),
                'mean_clearance_m': average(
                    group, 'min_clearance_m'
                ),
                'mean_risk': average(
                    group, 'average_risk'
                ),
                'mean_uncertainty': average(
                    group, 'average_uncertainty'
                ),
                'mean_critical_ratio_pct': average(
                    group, 'critical_ratio_pct'
                ),
                'mean_collision_events': average(
                    group, 'collision_events'
                )
            })

    if output:

        with (RESULTS / 'comparison.csv').open(
            'w', newline='', encoding='utf-8'
        ) as f:

            writer = csv.DictWriter(
                f,
                fieldnames=list(output[0])
            )

            writer.writeheader()
            writer.writerows(output)

    return output


def main():

    if not SUMMARY.exists():
        print('HIBA: A summary.csv nem található.')
        return

    rows = read_results()

    if not rows:
        print('HIBA: Nincsenek mérési eredmények.')
        return

    DIAGRAMS.mkdir(
        parents=True,
        exist_ok=True
    )

    comparisons = [
        (
            'success',
            'Sikeres célba érkezések aránya',
            'Sikeresség (%)',
            'success_rate.png',
            False
        ),
        (
            'duration_s',
            'Sikeres futások átlagos menetideje',
            'Idő (s)',
            'duration.png',
            True
        ),
        (
            'path_length_m',
            'Sikeres futások átlagos úthossza',
            'Úthossz (m)',
            'path_length.png',
            True
        ),
        (
            'average_speed_mps',
            'Átlagos haladási sebesség',
            'Sebesség (m/s)',
            'speed.png',
            False
        ),
        (
            'min_clearance_m',
            'Futásonkénti minimális szabad távolság átlaga',
            'Távolság (m)',
            'clearance.png',
            False
        ),
        (
            'average_risk',
            'Átlagos kockázati érték',
            'Kockázat',
            'risk.png',
            False
        ),
        (
            'average_uncertainty',
            'Átlagos mérési bizonytalanság',
            'Bizonytalanság',
            'uncertainty.png',
            False
        ),
        (
            'critical_ratio_pct',
            'Kritikus kockázati állapot aránya',
            'Arány (%)',
            'critical_risk.png',
            False
        ),
        (
            'collision_events',
            'Megakadályozott ütközési események átlaga',
            'Események száma',
            'collisions.png',
            False
        )
    ]

    for item in comparisons:
        plot_comparison(rows, *item)

    summary = create_group_summary(rows)

    print('\n--- ÖSSZESÍTETT EREDMÉNYEK ---')

    for row in summary:

        print(
            row['scenario'],
            row['mode'],
            f"Sikeresség: {row['success_rate_pct']:.1f}%",
            f"Futtatások: {row['runs']}"
        )

    print('\nDiagramok:', DIAGRAMS)
    print(
        'Összehasonlító táblázat:',
        RESULTS / 'comparison.csv'
    )


if __name__ == '__main__':
    main()
