import csv

import matplotlib.pyplot as plt
import matplotlib.ticker as ticker

time = []
ascent_rate = []
vent_cmds = []
altitude = []
filtered_ascent_rate = []
helium_mass = []
balloon_volume = []
balloon_temperature = []
vent_mass_flow = []
superpressure = []
wind = []

with open('sim_output.csv', 'r') as csvfile:
    plots = csv.reader(csvfile, delimiter=',')
    next(plots)  # skip header

    for row in plots:
        time.append(float(row[0]) / 60)
        altitude.append(int(row[1]) / 1000)
        vent_cmds.append(int(row[2]))
        ascent_rate.append(int(row[3]) / 1000)
        filtered_ascent_rate.append(int(row[4]) / 1000)
        helium_mass.append(float(row[5]))
        balloon_volume.append(float(row[6]))
        superpressure.append(float(row[7]))
        balloon_temperature.append(float(row[8]))
        vent_mass_flow.append(float(row[9]))
        wind.append(float(row[10]))

fig, ax1 = plt.subplots()

color = 'tab:blue'
# ax1.get_yaxis().set_ticks([])
ax1.set_xlabel('Time (min)')
ax1.xaxis.set_major_locator(ticker.MultipleLocator(30))
ax1.set_ylabel('Vent Open', color=color)
ax1.plot(time, vent_cmds, color=color, alpha=0.2)

ax2 = ax1.twinx()

color = 'tab:red'
ax2.set_ylabel('Altitude (m)', color=color)
ax2.plot(time, altitude, color=color)
ax2.ticklabel_format(useOffset=False, style='plain')

ax3 = ax1.twinx()

ax3.spines.right.set_position(("axes", 1.2))

color = 'tab:green'
ax3.set_ylabel('Ascent Rate (m/s)', color=color)
ax3.plot(time, ascent_rate, color=color, alpha=0.2)
ax3.plot(time, filtered_ascent_rate, color=color, alpha=0.4)


fig.tight_layout()

# Internal balloon state: useful for seeing the effect of the plant model.
fig2, (ax_mass, ax_volume, ax_temp) = plt.subplots(3, 1, sharex=True)

ax_mass.plot(time, helium_mass, color='tab:purple')
ax_mass.set_ylabel('Helium Mass (kg)')

ax_volume.plot(time, balloon_volume, color='tab:brown')
ax_volume.set_ylabel('Balloon Volume (m^3)')

ax_temp.plot(time, balloon_temperature, color='tab:orange')
ax_temp.set_ylabel('Gas Temp (K)')
ax_temp.set_xlabel('Time (min)')
ax_temp.xaxis.set_major_locator(ticker.MultipleLocator(30))

fig2.tight_layout()

# Relationships between internal state variables.  The scatter points are
# colored by flight time so the ascent/float/vent phases are visible.
stride = max(1, len(time) // 3000)
t_sub = time[::stride]
fig3, axes = plt.subplots(2, 2, figsize=(11, 8), constrained_layout=True)

scatter = axes[0][0].scatter(helium_mass[::stride], ascent_rate[::stride],
                             c=t_sub, cmap='viridis', s=4, alpha=0.5)
axes[0][0].set_xlabel('Helium Mass (kg)')
axes[0][0].set_ylabel('Ascent Rate (m/s)')
axes[0][0].set_title('Ascent rate vs helium mass')

axes[0][1].scatter([a / 1000 for a in altitude[::stride]],
                   balloon_volume[::stride], c=t_sub,
                   cmap='viridis', s=4, alpha=0.5)
axes[0][1].set_xlabel('Altitude (km)')
axes[0][1].set_ylabel('Balloon Volume (m^3)')
axes[0][1].set_title('Volume vs altitude')

venting = [(sp, flow) for sp, flow in zip(superpressure, vent_mass_flow)
           if flow > 0]
if venting:
    vent_sp, vent_flow = zip(*venting)
    axes[1][0].scatter(vent_sp, vent_flow, s=8, alpha=0.5,
                       color='tab:red')
axes[1][0].set_xlabel('Superpressure (Pa)')
axes[1][0].set_ylabel('Vent Mass Flow (kg/s)')
axes[1][0].set_title('Vent flow vs superpressure (vent-open only)')

axes[1][1].scatter([a / 1000 for a in altitude[::stride]],
                   balloon_temperature[::stride], c=t_sub, cmap='viridis',
                   s=4, alpha=0.5)
axes[1][1].set_xlabel('Altitude (km)')
axes[1][1].set_ylabel('Gas Temp (K)')
axes[1][1].set_title('Gas temperature vs altitude')

for row in axes:
    for ax in row:
        ax.grid(alpha=0.25)

fig3.colorbar(scatter, ax=axes, label='Time (min)', shrink=0.8)

plt.show()
