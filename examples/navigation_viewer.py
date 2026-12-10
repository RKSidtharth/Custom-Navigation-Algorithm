"""Interactive grid planner. Run python -m examples.navigation_viewer."""
import matplotlib.pyplot as plt
from matplotlib.widgets import Button, RadioButtons
from algorithms.grid_search import astar, jps
from algorithms.adaptive.adaptive_planner import AdaptivePlanner
from core.search_trace import sink
from environments.grid_generator import GRID_CASES, generate


class Viewer:
    def __init__(self):
        self.fig, self.ax = plt.subplots()
        self.fig.subplots_adjust(left=.28, bottom=.2)
        self.map_index = 0
        self.alg = RadioButtons(self.fig.add_axes([.01,.6,.21,.23]), ["adaptive","jps","astar"])
        self.mode = RadioButtons(self.fig.add_axes([.01,.3,.21,.23]), ["obstacle","start","goal"])
        self.buttons = []
        for i,(label,fn) in enumerate([("Plan",self.plan),("Replay",self.replay),("Next map",self.reset)]):
            button = Button(self.fig.add_axes([.26+i*.23,.03,.2,.08]),label)
            button.on_clicked(fn)
            self.buttons.append(button)
        self.timer = self.fig.canvas.new_timer(interval=30)
        self.timer.add_callback(self.frame)
        self.fig.canvas.mpl_connect("button_press_event", self.click)
        self.reset()

    def reset(self,event=None):
        self.case = GRID_CASES[self.map_index % len(GRID_CASES)]
        self.map_index += 1
        self.grid,self.start,self.goal = generate(self.case)
        self.engine = AdaptivePlanner(self.grid)
        self.clear()

    def clear(self):
        self.timer.stop()
        self.events = []
        self.result = None
        self.front, self.closed = set(), set()
        self.draw()

    def click(self,event):
        if event.inaxes != self.ax:
            return
        cell = round(event.ydata),round(event.xdata)
        if not self.grid.in_bounds(cell):
            return
        mode = self.mode.value_selected
        if mode == "obstacle" and cell not in (self.start,self.goal):
            blocked = self.grid.free(cell)
            self.grid.set_obstacle(cell,blocked)
            self.engine.set_obstacle(cell,blocked)
        elif mode in ("start","goal") and self.grid.free(cell):
            setattr(self,mode,cell)
        self.clear()

    def plan(self,event=None):
        self.clear()
        token = sink.set(self.events.append)
        try:
            name = self.alg.value_selected
            self.result = (self.engine.plan(self.start,self.goal) if name == "adaptive" else
                           (astar if name == "astar" else jps).plan(self.grid,self.start,self.goal))
        finally:
            sink.reset(token)
        self.replay()

    def replay(self,event=None):
        if self.result:
            self.index = 0
            self.front.clear()
            self.closed.clear()
            self.timer.start()

    def frame(self):
        for kind,cell in self.events[self.index:self.index+20]:
            if kind == "open":
                self.front.add(cell)
            else:
                self.front.discard(cell)
                self.closed.add(cell)
        self.index += 20
        if self.index >= len(self.events):
            self.timer.stop()
        self.draw()

    def draw(self):
        self.ax.clear()
        h,w = self.grid.shape
        self.ax.imshow([[not self.grid.free((r,c)) for c in range(w)] for r in range(h)],
                       cmap="Greys",vmin=0,vmax=1)
        for cells,color in [(self.closed,"lightblue"),(self.front,"orange")]:
            if cells:
                rows,cols = zip(*cells)
                self.ax.scatter(cols,rows,s=8,c=color)
        title = self.case
        if self.result and self.index >= len(self.events):
            r = self.result
            if r.path:
                rows,cols = zip(*r.path)
                self.ax.plot(cols,rows,color="green")
            title += f" | {r.algorithm} | cost {r.path_cost} | expanded {r.statistics.nodes_expanded}"
        self.ax.plot(self.start[1],self.start[0],"go")
        self.ax.plot(self.goal[1],self.goal[0],"rx")
        self.ax.set_title(title,fontsize=9)
        self.fig.canvas.draw_idle()


if __name__ == "__main__":
    viewer = Viewer()
    plt.show()
