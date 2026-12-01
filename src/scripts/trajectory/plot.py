"""Plot model-based comparisons from the host simulator."""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from .route import ARC, ENTRY, EXIT, GAP, circle, tangent


def plot_result(directory, path, traces):
    fig, (ax,vx) = plt.subplots(2,1,figsize=(9,7),layout="constrained")
    arc = circle(np.linspace(0,ARC,350))
    end = np.array([ENTRY,GAP])+EXIT*tangent(path.bearing)
    marked = np.vstack(([0,0],arc,end))
    ax.plot(*marked.T, color="0.45", ls="--", label="Marked centerline")
    for trace,label,color in traces:
        ax.plot(trace[:,1],trace[:,2],color=color,lw=1.4,label=label)
        vx.plot(trace[:,0],trace[:,3],color=color,lw=1.5,label=label)
    ax.set(aspect="equal", xlabel="Forward from start (m)", ylabel="Left (m)",title="Simulated Lecture 10 route")
    vx.set(xlabel="Time from start (s)",ylabel="Speed (m/s)")
    for panel in (ax,vx):
        panel.legend(fontsize=8)
        panel.grid(alpha=.2)
    fig.savefig(directory/"comparison.png",dpi=160)
    plt.close(fig)
