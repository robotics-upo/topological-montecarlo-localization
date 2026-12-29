Package for storing graphs with sewer information content:
               
               - Earth Location. Defines an earth location in terms of altitude, longitude and latitude.
               - Sewer Graph. Graph composed by Earth locations that can be FORKS or MANHOLES for the moment


It includes test files (see executables)

The coordinate-based A* route can be visualized in RViz with:

```bash
roslaunch sewer_graph test_planner.launch start_vertex:=0 goal_vertex:=719
```

The launch defaults to `test/gis_graph`; set `graph_file`, `start_vertex`, and
`goal_vertex` to select a different graph and route. The selected path is
published as a green `LINE_STRIP` marker in the `best_route` namespace.
The plan uses its own `/plan_marker` topic and RViz display, separate from the
graph markers on `/visualization_marker`. Blue and red circles mark the start
and goal vertices, respectively. Yellow node numbers are published separately
for every graph vertex on `/graph_node_labels`.

