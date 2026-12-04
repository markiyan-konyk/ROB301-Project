"""Live /belief bars, following the lab_3/live_plot.py event-loop structure."""
import math
import os
import signal
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float64MultiArray

from .logic import FIRST_OFFICE

REDRAW_PERIOD = 0.2


class BeliefPlot(Node):
    def __init__(self):
        super().__init__('belief_plot')
        self.belief = None
        self.create_subscription(Float64MultiArray, '/belief', self.on_belief, 10)

    def on_belief(self, msg):
        if len(msg.data) == 11 and all(math.isfinite(p) and 0 <= p <= 1 for p in msg.data):
            self.belief = list(msg.data)


def main(args=None):
    if not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
        return
    import matplotlib.pyplot as plt
    if plt.get_backend().lower() == 'agg':
        return
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    stop = []
    previous_handler = signal.signal(signal.SIGINT, lambda *_: stop.append(True))
    node = BeliefPlot()
    try:
        fig, ax = plt.subplots(figsize=(8, 4))
        offices = list(range(FIRST_OFFICE, FIRST_OFFICE+11))
        bars = ax.bar(offices, [0]*11)
        ax.set(xticks=offices, ylim=(0, 1), xlabel='Office', ylabel='Probability',
               title='Waiting for /belief')
        fig.tight_layout()
        plt.show(block=False)
        last = 0.0
        while rclpy.ok() and not stop and plt.fignum_exists(fig.number):
            rclpy.spin_once(node, timeout_sec=.02)
            now = time.monotonic()
            if node.belief is not None and now-last >= REDRAW_PERIOD:
                best = max(range(11), key=node.belief.__getitem__)
                for i, bar in enumerate(bars):
                    bar.set_height(node.belief[i])
                    bar.set_color('orange' if i == best else 'steelblue')
                ax.set_title(f'Best guess: office {best+FIRST_OFFICE} (p = {node.belief[best]:.2f})')
                fig.canvas.draw_idle()
                last = now
            plt.pause(.001)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        plt.close('all')
        node.destroy_node()
        rclpy.try_shutdown()
        signal.signal(signal.SIGINT, previous_handler)


if __name__ == '__main__':
    main()
