# Lanelet2 Routing

> How a Lanelet2 HD map describes lanes, and how its routing graph finds a route from one lane to another. Used by: [[waypoint_node]]

## 1. Concepts

<details>
<summary><b>HD maps and lanelets</b></summary>

A navigation map for people knows roads. An automated vehicle needs to know lanes. It has to know where each lane is to within centimetres, which way traffic flows in it, which lanes it may change into, and where it must stop. A map with that detail is called an HD (high definition) map.

Lanelet2 is an open HD map format and C++ library, with Python bindings, from KIT and FZI in Karlsruhe. Its basic unit is the **lanelet**. A lanelet is one short piece of one lane, driven in one direction. It is defined by two borders, a left bound and a right bound, each a line of points. The direction of travel follows the order of the points. The **centerline** halfway between the bounds is the natural driving line, and the library computes it for you.

<p align="center"><img src="images/lanelet2-lanelet-anatomy.svg" alt="Four lanelets on a two-lane road, with their bounds, centerlines and a regulatory element" width="720"></p>

The figure shows a two-lane road cut into four lanelets. Lanelets that sit side by side share a border. A and C share the dashed line, so it is the left bound of A and the right bound of C at the same time. Lanelets that follow each other share their end points. B starts where A ends. These shared pieces are how the library knows which lanelets connect, without anyone listing the connections by hand.

The type of each border line carries meaning too. A dashed line may be crossed, so a lane change between A and C is allowed. A solid line may not be crossed.

</details>

<details>
<summary><b>Map primitives and the file format</b></summary>

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/lanelet2_routing-primitives-dark.svg">
  <img alt="Points make line strings, and line strings make lanelets, areas and rules" src="images/diagrams/lanelet2_routing-primitives-light.svg">
</picture>

<sub>Each arrow points from a primitive to one that is built from it or refers to it.</sub>

A Lanelet2 map is built from a few kinds of primitives.

- **Point.** A position with an id.
- **LineString.** An ordered list of points, with tags such as `type=line_thin` and `subtype=dashed`. Lane borders, stop lines and curbs are all line strings.
- **Lanelet.** Two line strings, the left and the right bound, plus tags such as `subtype=road` and `one_way=yes`.
- **Area.** A closed outline for space without lanes, such as a parking lot.
- **Regulatory element.** A traffic rule that applies to some lanelets (next concept).

Maps are stored as OpenStreetMap XML (`.osm`). Points are OSM nodes with latitude and longitude, line strings are OSM ways, and lanelets and regulatory elements are OSM relations. That means common OSM editors such as JOSM can open and edit them. Positions are stored in latitude and longitude, so the loader needs a projection to turn them into metres (see the projection concept below).

</details>

<details>
<summary><b>Regulatory elements and traffic rules</b></summary>

A **regulatory element** is a rule attached to the map. It refers to the geometry that defines it, for example the stop line and the light itself for a traffic light. Each lanelet the rule applies to refers back to it. Common types are traffic lights, traffic signs, speed limits and right of way at intersections. Lanelet2's example map, for instance, has 371 lanelets and 9 regulatory elements, made of 6 traffic lights, 2 right of way rules and 1 speed limit.

The map only stores facts. A **traffic rules** object interprets them for one kind of road user in one country. It is created from a location and a participant, for example `Locations.Germany` and `Participants.Vehicle`.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/lanelet2_routing-traffic-rules-dark.svg">
  <img alt="A traffic rules object answers questions about the map for one road user" src="images/diagrams/lanelet2_routing-traffic-rules-light.svg">
</picture>

The same map gives different answers to a car, a bicycle and a pedestrian. A bike lane is passable for a bicycle and not for a car. The routing graph below is always built for one traffic rules object, so it only contains moves that this road user may make.

</details>

<details>
<summary><b>Map projection and the origin</b></summary>

```text
lat, lon (degrees) → UTM easting, northing (metres) → minus the origin → local x, y (metres)
```

Geometry such as lengths, angles and curves is easiest in flat metres, but the map and GNSS both use latitude and longitude on a round Earth. A **map projection** flattens the Earth's surface onto a plane. Lanelet2's `UtmProjector` uses UTM (Universal Transverse Mercator). UTM splits the Earth into 60 zones, each 6° of longitude wide, and projects each zone onto its own plane. Inside a zone the scale is wrong by less than about 0.1%, which is far below lane width over a few kilometres.

UTM coordinates are large numbers, millions of metres north of the equator. A 32-bit float, which RViz and many graphics tools use, keeps only about 7 significant digits. At 4,700,000 m that leaves a resolution of about half a metre, too coarse for a lane. So the projector takes an **origin**, a latitude and longitude near the map, and returns coordinates relative to it. Small numbers keep full precision.

As an example, with the origin at (49.0, 8.4), the point (49.001, 8.401) comes out at x = 74.0 m east and y = 110.6 m north. The origin itself comes out at (0, 0).

> [!IMPORTANT]
> Every program that shares coordinates with the map must use the same origin. If the GNSS transform and the planner use different origins, the vehicle and its path appear shifted from each other by the difference.

</details>

<details>
<summary><b>The routing graph</b></summary>

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/lanelet2_routing-graph-dark.svg">
  <img alt="The routing graph of the four lanelets, with distance costs" src="images/diagrams/lanelet2_routing-graph-light.svg">
</picture>

The routing graph turns the map into a graph in the computer science sense. Every lanelet is a vertex, and every move between lanelets is an edge. The diagram is the graph of the four lanelets in the figure above, with the cost of each edge under the default distance costs (next concept). Lane changes go both ways, so each one is a pair of arrows.

Lanelet2 knows these relations between lanelets.

| Relation | Meaning | Edge in the graph |
|---|---|---|
| succeeding | B starts where A ends | yes |
| left, right | side by side, and a lane change is allowed | yes |
| adjacent left, adjacent right | side by side, but the border may not be crossed | no |
| conflicting | the shapes overlap, as in an intersection | no |
| area | an area that can be entered from the lanelet | yes |

The graph is built once, from the map and one traffic rules object. Lanelets that the road user may not enter, and lane changes it may not make, never become edges.

</details>

<details>
<summary><b>Routing costs</b></summary>

Each edge has a cost, and the router looks for the cheapest chain of edges. Lanelet2 ships two cost modules, and a graph built with the defaults has both.

| Cost id | Module | Cost of a succeeding edge | Cost of a lane change |
|---|---|---|---|
| 0 | distance | $`\frac{1}{2}(\ell_{from} + \ell_{to})`$, half of each lanelet's length | 10 m |
| 1 | travel time | the same, but each length divided by its speed limit | 5 s |

Half of each length is used because the router assumes you start and stop in the middle of a lanelet. The fixed lane change cost makes the router prefer staying in lane when two routes are about as long.

In the graph above, A to D can go A, B, D or A, C, D. The first costs 50 + 10 = 60, and the second costs 10 + 50 = 60. Both are equal, so the router may change lanes early or late. Its result is just one of the cheapest paths.

</details>

<details>
<summary><b>Shortest path, route and path</b></summary>

```text
start and goal lanelets → getRoute(start, goal, costId) → Route → route.shortestPath() → LaneletPath
```

The router uses Dijkstra's algorithm. It starts at the start lanelet with cost 0 and keeps a queue of lanelets ordered by the cheapest cost found so far. It always expands the cheapest one next, and stops when the goal comes out of the queue. Because costs are never negative, the first time it reaches the goal it has the cheapest path.

Lanelet2 wraps the result in two objects. A **Route** holds all lanelets that can be used to reach the goal without driving onto another road, including neighbouring lanes. A **LaneletPath**, from `route.shortestPath()`, is the single cheapest ordered list of lanelets.

> [!WARNING]
> A LaneletPath can contain lane changes. Two lanelets that follow each other in the list are then side by side, not end to end. Code that joins their centerlines end to start draws a line back to the start of the next lane. Either check the relation between neighbours, or plan the lane change as its own manoeuvre.

<p align="center"><img src="images/lanelet2-lane-change-hairpin.svg" alt="A route with a lane change joined end to start turns back on itself twice" width="700"></p>

A third type, the **LaneletSequence**, is a run of lanelets joined end to end only, like one lane. It ends where a lane change would be needed.

</details>

<details>
<summary><b>Matching a point to the map</b></summary>

Before routing, the start and the goal have to become lanelets. `lanelet2.geometry.findNearest(layer, point, n)` returns the `n` lanelets closest to a point, with their distances. A point inside a lanelet has distance 0.

This is simple, but it has limits. At an intersection several lanelets overlap, and all of them have distance 0. The nearest lanelet may then run in a different direction from the vehicle. A careful matcher also compares the vehicle's heading with each lanelet's direction, or keeps several candidates and lets the router decide.

</details>

<details>
<summary><b>Searching with extra constraints (A*)</b></summary>

Lanelet2's router minimizes length or time. It doesn't know how tightly a vehicle can turn. A route can be the shortest and still contain a corner that a long vehicle can't take in one go. A custom search can add that check.

A\* is Dijkstra with a hint. Each candidate is ranked by $`f = g + h`$, where $`g`$ is the cost so far and $`h`$ is an estimate of the cost still to go, such as the straight-line distance to the goal. As long as $`h`$ never overestimates, A\* still finds the cheapest path, and it usually expands far fewer candidates.

To respect a turning radius, the search builds the path of each complete candidate route, measures its tightest turn, and rejects routes below the limit. Then it carries on to the next cheapest route. The tightest turn can be estimated from three points on the path, as the radius of the circle through them, $`R = \frac{abc}{4A}`$, where $`a`$, $`b`$, $`c`$ are the side lengths of the triangle and $`A`$ is its area.

</details>

## 2. In our stack

[[waypoint_node]] is the only user. It makes these choices.

- It loads the map with a `UtmProjector` around `map_origin_lat` and `map_origin_lon`, the same origin that [[shuttle_tf_node]] uses for the `map` frame.
- It builds one routing graph at startup, with German traffic rules for a vehicle (`Locations.Germany`, `Participants.Vehicle`) and the default costs.
- It snaps the start and the goal to the single nearest lanelet with `findNearest`, without a heading check.
- It routes with `getRoute(start, goal, 0)`, so the distance cost, and takes `shortestPath()`.
- It joins the centerlines of successive lanelets end to start. It checks each step with `following(lanelet, False)`, which lists successors only. At a lane change it keeps to the old lane up to the middle of the side by side lanelets and moves across on an S-curve.
- Its helper class also has an A\* search with a turning radius check, but the node doesn't call it. On our map that search finds no route for five of the nine simulation test routes, because their corners are tighter than the shuttle can turn. The node only measures the finished path and warns about such a corner.

## 3. References

- F. Poggenhans et al., "Lanelet2: A high-definition map framework for the future of automated driving," *IEEE ITSC*, 2018.
- P. Bender, J. Ziegler and C. Stiller, "Lanelets: Efficient map representation for autonomous driving," *IEEE Intelligent Vehicles Symposium*, 2014.
- Lanelet2 source and docs: https://github.com/fzi-forschungszentrum-informatik/Lanelet2
- Lanelet2 primitives: https://github.com/fzi-forschungszentrum-informatik/Lanelet2/blob/master/lanelet2_core/doc/LaneletPrimitives.md
- Lanelet2 routing, with figures of routes and paths: https://github.com/fzi-forschungszentrum-informatik/Lanelet2/blob/master/lanelet2_routing/README.md
- Lanelet2 traffic rules: https://github.com/fzi-forschungszentrum-informatik/Lanelet2/blob/master/lanelet2_traffic_rules/README.md
- E. W. Dijkstra, "A note on two problems in connexion with graphs," *Numerische Mathematik*, 1959.
- P. E. Hart, N. J. Nilsson and B. Raphael, "A formal basis for the heuristic determination of minimum cost paths," *IEEE Transactions on Systems Science and Cybernetics*, 1968.
- J. P. Snyder, *Map Projections: A Working Manual*, USGS Professional Paper 1395, 1987.
