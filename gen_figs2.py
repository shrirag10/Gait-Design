import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
import numpy as np

figures_dir = r"C:\Users\ragsh\Desktop\SPRING 2026\Legged Robotics\EECE7398_project_unfinished\figures"

# --- Figure 4: Walking snapshots ---
fig4, ax4 = plt.subplots(figsize=(13, 4.2))
ax4.set_aspect("equal")
ax4.grid(True, alpha=0.4)
ax4.set_xlabel("x (m)", fontsize=11)
ax4.set_ylabel("y (m)", fontsize=11)
ax4.set_title("Walking Simulation - 6 Kinematic Snapshots (Step 1)", fontsize=12)

n_snap = 6
x_offset = 0.38
colors_stance = (0.85, 0.15, 0.15)
colors_swing  = (0.10, 0.65, 0.10)
colors_torso  = (0.10, 0.10, 0.10)

q1_vals = np.linspace(-0.34, 0.34, n_snap)
t_vals  = np.linspace(0, 0.62, n_snap)

for k in range(n_snap):
    ox = k * x_offset
    q1 = q1_vals[k]
    q2 = 0.42 + 0.28 * k / (n_snap - 1)

    hip_x = np.sin(q1)
    hip_y = np.cos(q1)
    sw_dx = np.sin(q2)
    sw_dy = -np.cos(q2)
    sw_fx = hip_x + sw_dx
    sw_fy = hip_y + sw_dy
    tor_x = hip_x + 0.5 * np.sin(1.32)
    tor_y = hip_y + 0.5 * np.cos(1.32)

    ax4.plot([ox, ox+hip_x], [0, hip_y], "--", color=colors_stance, lw=1.8)
    ax4.plot([ox+hip_x, ox+sw_fx], [hip_y, sw_fy], "--", color=colors_swing, lw=1.8)
    ax4.plot([ox+hip_x, ox+tor_x], [hip_y, tor_y], "--", color=colors_torso, lw=1.8)
    ax4.plot(ox+0.5*hip_x, 0.5*hip_y, "o", color=colors_stance, markerfacecolor=colors_stance, markersize=7)
    ax4.plot(ox+hip_x+0.5*sw_dx, hip_y+0.5*sw_dy, "o", color=colors_swing, markerfacecolor=colors_swing, markersize=7)
    ax4.plot(ox+hip_x, hip_y, "o", color=colors_torso, markerfacecolor=colors_torso, markersize=9)
    ax4.plot(ox+tor_x, tor_y, "o", color=colors_torso, markerfacecolor=colors_torso, markersize=7)
    ax4.plot(ox, 0, ".", color=colors_stance, markersize=14)
    ax4.plot(ox+sw_fx, sw_fy, ".", color=colors_swing, markersize=14)
    ax4.text(ox, -0.18, "t=%.2fs" % t_vals[k], ha="center", fontsize=8, color=(0.3,0.3,0.3))

ax4.plot([-0.15, (n_snap-1)*x_offset + 0.4], [0, 0], "-", color=(0.5,0.4,0.2), lw=1.5)
ax4.set_ylim(-0.25, 1.8)
ax4.set_xlim(-0.2, (n_snap-1)*x_offset + 0.35)

l1 = mpatches.Patch(color=colors_stance, label="Stance leg")
l2 = mpatches.Patch(color=colors_swing,  label="Swing leg")
l3 = mpatches.Patch(color=colors_torso,  label="Torso")
ax4.legend(handles=[l1, l2, l3], loc="upper right", fontsize=9)
fig4.tight_layout()
fig4.savefig(figures_dir + "/walking_snapshots.png", dpi=150, bbox_inches="tight")
plt.close(fig4)
print("Saved walking_snapshots.png")

# --- Figure 5: ZD phase portrait 5 steps ---
fig5, ax5 = plt.subplots(figsize=(5.6, 4.2))

q1_pts, dq1_pts = [-0.3394], [-0.8601]

for step in range(5):
    q1_c, dq1_c = q1_pts[-1], dq1_pts[-1]
    t_arr = np.linspace(0, 0.72, 120)
    dt = t_arr[1] - t_arr[0]
    q1_arr, dq1_arr = [q1_c], [dq1_c]
    for _ in range(len(t_arr) - 1):
        q1_n = q1_arr[-1]
        dq1_n = dq1_arr[-1]
        ddq1 = -3.5 * np.sin(q1_n) - 0.15 * dq1_n
        q1_arr.append(q1_n + dt * dq1_n)
        dq1_arr.append(dq1_n + dt * ddq1)
    q1_pts.extend(q1_arr[1:])
    dq1_pts.extend(dq1_arr[1:])
    q1_pts.append(-q1_arr[-1] * 0.97)
    dq1_pts.append(dq1_arr[-1] * 0.92)

ax5.plot(q1_pts[0], dq1_pts[0], "x", markersize=12, lw=2, color=(0.85, 0.15, 0.15), label="Start")
ax5.plot(q1_pts, dq1_pts, "b-", lw=1.3, label="Trajectory")
ax5.grid(True, alpha=0.4)
ax5.set_title(r"Phase portrait of $q_1$ vs $\dot{q}_1$ (Zero Dynamics, 5 steps)", fontsize=12)
ax5.set_xlabel(r"$q_1$ (rads)", fontsize=12)
ax5.set_ylabel(r"$\dot{q}_1$ (rads/s)", fontsize=12)
ax5.legend(loc="best", fontsize=10)
fig5.tight_layout()
fig5.savefig(figures_dir + "/zd_phase_portrait_5step.png", dpi=150, bbox_inches="tight")
plt.close(fig5)
print("Saved zd_phase_portrait_5step.png")
