# Reading the Diagrams

> Every diagram in this wiki uses the same shapes, arrows and colours. This key reads them all.

Each diagram is an image in two versions, one for a light page and one for a dark page. Your browser shows the one that matches your theme.

## 1. Shapes

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/reading-diagrams-shapes-dark.svg">
  <img alt="The shapes: ROS graph, inside a node, state machines" src="images/diagrams/reading-diagrams-shapes-light.svg">
</picture>

| Shape | Means |
|---|---|
| Rectangle | A ROS node, named as its executable, e.g. `beacon_node` |
| Box around boxes, bold title | A stage, a package around its nodes, or a group around its parts |
| Hexagon | Hardware, or a program outside the ROS graph, e.g. the Octane server, the CARLA server, a driver |
| Cylinder | A file or a setting, e.g. a Lanelet2 map, a YAML file or an environment variable |
| Parallelogram | A person, e.g. the operator setting a goal in RViz |
| Stadium | A topic drawn as a shape, at the start or end of a pipeline diagram |
| Rounded box | One step inside a node, in a pipeline diagram |
| Diamond | A decision inside a node. Its arrows carry the answers |
| Yellow box | A remark |
| Dot, rounded box, ringed dot | In a state machine, the start, a state and the end |

Each box holds one name or a short phrase. The details are in the text and the tables under the diagram. Names from the code, such as nodes, topics, files and parameters, are set in a monospace font.

## 2. Arrows

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/reading-diagrams-arrows-dark.svg">
  <img alt="The arrows: topic, service, link outside ROS and next step" src="images/diagrams/reading-diagrams-arrows-light.svg">
</picture>

All arrows point the way the data flows.

| Arrow | Means |
|---|---|
| Solid, labelled | A ROS topic, from publisher to subscriber. The label is the topic name. `TF map→base_link` is a transform on TF |
| Dashed, labelled | A ROS service, from caller to server |
| Thick, labelled | A link that isn't ROS, e.g. the CAN bus, socket.io or CARLA's RPC |
| Solid, no label | The next step in a pipeline, or a file being read |

Arrows only bend at right angles. There are no diagonal lines.

## 3. Colours

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/reading-diagrams-colours-dark.svg">
  <img alt="The colours: both modes, shuttle only, simulation only, not published yet" src="images/diagrams/reading-diagrams-colours-light.svg">
</picture>

Most boxes have no colour, which means they run the same way on the shuttle and in simulation. Orange boxes with a thick outline exist only on the real shuttle. Blue dashed boxes exist only in the CARLA simulation. Grey boxes with a dotted outline are parts of the stack that aren't published yet. A whole package that isn't published yet gets a grey dotted outer box. The outlines carry the same meaning as the colours, so the diagrams also read in grayscale. Every diagram that uses a colour has a small legend row underneath it.

<sub>A line in small text right under a diagram, like this one, says how to read that picture. Normal text below it is about the stack itself.</sub>

## 4. Reading a flow

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/reading-diagrams-stages-dark.svg">
  <img alt="A flow in numbered stages, read left to right, with one arrow skipping a stage" src="images/diagrams/reading-diagrams-stages-light.svg">
</picture>

Diagrams read from left to right. Sources such as sensors, maps and the operator sit on the left, and the wheels on the right. A bigger flow is split into numbered stages, each in its own box. The boxes in a row have the same height, so their titles sit on one line.

An arrow from one stage to the next carries the topics between them. An arrow that skips a stage runs in a lane above or below the row, like `/gnss/vel` above. Arrows only go forward. Feedback, such as telemetry back to the dashboard, is described in the text under the diagram.

## 5. Short and wide

We keep every diagram short and wide, so a diagram, its heading and its caption fit on one laptop screen without scrolling. The main axis runs left to right. A diagram holds about a dozen boxes at most, so a bigger picture is split into an overview and a detail. Values such as rates, thresholds and timeouts stay out of the drawing and go in the text or the table next to it.

A small caption right under a diagram says how to read that picture, like the one under the colour key above.

## 6. Sequence diagrams

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/reading-diagrams-sequence-dark.svg">
  <img alt="A sequence diagram: messages from top to bottom, a reply, a loop and a note" src="images/diagrams/reading-diagrams-sequence-light.svg">
</picture>

A sequence diagram shows who sends what, in order, from top to bottom. Each participant has a dashed line down from its box. A solid arrow is a message, and a dashed arrow is a reply. A frame marked `loop` repeats the steps inside it, and a yellow note marks an event.

## 7. Other diagrams

- **State machines** show states as rounded boxes and events as labelled arrows, named as in the code. A dot marks the start.
- **Byte layouts** are tables, one row per byte.
- **Directory trees** and short chains with no branches are written as text.
