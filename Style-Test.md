# Style Test

A temporary page that tries every formatting feature on this wiki. Each section shows the syntax in a collapsed block, then the live result. Delete this page once the results are noted.

[[_TOC_]]

---

## 1. Alerts

Coloured callout boxes for notes and warnings.

<details>
<summary>Syntax</summary>

````markdown
> [!NOTE]
> Useful information that readers should know.

> [!WARNING]
> A `cansend` on the real bus moves the shuttle.
````

</details>

> [!NOTE]
> Useful information that readers should know.

> [!TIP]
> `candump -td can0` shows the time between frames.

> [!IMPORTANT]
> The E-stop can only be cleared by cycling the shuttle's power.

> [!WARNING]
> A `cansend` on the real bus moves the shuttle.

> [!CAUTION]
> An interface that is down still binds. The stack then drives a dead link.

## 2. Math

LaTeX formulas, inline or as a block.

<details>
<summary>Syntax</summary>

````markdown
Inline: $raw = 100\,\delta + 1500$

$$
\kappa = \frac{2 \sin \alpha}{L_d}
$$

```math
\text{physical} = \text{raw} \times \text{factor} + \text{offset}
```

Coloured text: $\color{red}{\textsf{red}}$ and $\color{green}{\textsf{green}}$
````

</details>

Inline: the steering value is $raw = 100\,\delta + 1500$, with $\delta$ in degrees.

A block with dollar signs:

$$
\kappa = \frac{2 \sin \alpha}{L_d}
$$

A block with a `math` code fence:

```math
\text{physical} = \text{raw} \times \text{factor} + \text{offset}
```

Coloured text through LaTeX: $\color{red}{\textsf{red}}$, $\color{green}{\textsf{green}}$, $\color{orange}{\textsf{orange}}$.

## 3. Collapsible sections

<details>
<summary>Syntax</summary>

````markdown
<details>
<summary><b>Closed by default</b></summary>

Hidden content.

</details>

<details open>
<summary><b>Open by default</b></summary>

Visible content that can be collapsed.

</details>
````

</details>

<details>
<summary><b>Closed by default</b></summary>

Hidden content, with a list inside.

- first point
- second point

</details>

<details open>
<summary><b>Open by default</b></summary>

Visible content that can be collapsed.

</details>

<details>
<summary><b>Nested</b></summary>

The outer block.

<details>
<summary><b>Inner block</b></summary>

The inner block.

</details>

</details>

## 4. Mermaid diagrams

Flowcharts and state diagrams are already on other pages. This one is a sequence diagram.

<details>
<summary>Syntax</summary>

````markdown
```mermaid
sequenceDiagram
    participant C as trajectory_controller
    participant S as socket_can_sender_node
    participant K as Kernel (can0)
    participant E as DBW ECU
    C->>S: /to_can_bus (0x101)
    S->>K: send()
    K->>E: frame on the CAN bus
```
````

</details>

```mermaid
sequenceDiagram
    participant C as trajectory_controller
    participant S as socket_can_sender_node
    participant K as Kernel (can0)
    participant E as DBW ECU
    C->>S: /to_can_bus (0x101)
    S->>K: send()
    K->>E: frame on the CAN bus
```

## 5. Code highlighting

<details>
<summary>Syntax</summary>

````markdown
```python
frame = create_command_frame(Gear.FORWARD, 0, 10, 5.18)
```

```diff
- 0 forward, 1 neutral (DBC signal table)
+ 0 neutral, 1 forward (what the shuttle uses)
```
````

</details>

```python
frame = create_command_frame(Gear.FORWARD, 0, 10, 5.18)
print(hex(frame.id))  # 0x101
```

```cpp
const auto fd = socket(PF_CAN, SOCK_RAW, CAN_RAW);
```

```bash
sudo ip link set can0 up type can bitrate 500000
```

```yaml
vehicle_bridge:
  zero_speed_tolerance: 0.1
```

A `diff` block colours whole lines red and green:

```diff
- 0 forward, 1 neutral (DBC signal table)
+ 0 neutral, 1 forward (what the shuttle uses)
```

## 6. Inline HTML

<details>
<summary>Syntax</summary>

````markdown
<kbd>Ctrl</kbd>+<kbd>C</kbd>
m/s<sup>2</sup> and CO<sub>2</sub>
<ins>inserted</ins>, ~~deleted~~, <mark>highlighted</mark>
<abbr title="Electronic Control Unit">ECU</abbr>
Line one<br>Line two
````

</details>

- **Keyboard keys:** stop the bridge with <kbd>Ctrl</kbd>+<kbd>C</kbd>.
- **Superscript and subscript:** 7.0 m/s<sup>2</sup>, CO<sub>2</sub>.
- **Inserted, deleted, highlighted:** <ins>inserted</ins>, ~~deleted~~, <mark>highlighted</mark>.
- **Abbreviation with a hover tooltip:** <abbr title="Electronic Control Unit">ECU</abbr>.
- **Line break inside a paragraph:** line one<br>line two.

A definition list:

<dl>
<dt>Dominant bit</dt>
<dd>A logical 0. It overrides a recessive bit on the bus.</dd>
<dt>Recessive bit</dt>
<dd>A logical 1.</dd>
</dl>

## 7. Images and layout

<details>
<summary>Syntax</summary>

````markdown
<p align="center">
  <img src="https://img.shields.io/badge/NiFT-shuttle-blue" width="300">
</p>

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="https://img.shields.io/badge/theme-dark-white">
  <img alt="Theme badge" src="https://img.shields.io/badge/theme-light-black">
</picture>
````

</details>

A centred image, resized to 300 px wide:

<p align="center">
  <img src="https://img.shields.io/badge/NiFT-shuttle-blue" width="300">
</p>

An image that changes with the GitHub theme. Switch between light and dark mode to see it change:

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="https://img.shields.io/badge/theme-dark-white">
  <img alt="Theme badge" src="https://img.shields.io/badge/theme-light-black">
</picture>

A row of badges:

![ROS 2](https://img.shields.io/badge/ROS_2-Humble-22314E) ![Python](https://img.shields.io/badge/Python-3.10-3776AB) ![C++](https://img.shields.io/badge/C++-17-00599C) ![License](https://img.shields.io/badge/license-Apache--2.0-blue)

<div align="center">

**Centred text through a div.**

</div>

## 8. Tables

<details>
<summary>Syntax</summary>

````markdown
| Left | Centre | Right |
|:---|:---:|---:|
| gear | 1 | 0x01 |
````

</details>

| Left | Centre | Right |
|:---|:---:|---:|
| gear | 1 | 0x01 |
| brake | 0 | 0x00 |
| steering | 1500 | 0x05DC |

## 9. Lists, emoji and links

<details>
<summary>Syntax</summary>

````markdown
- [x] done
- [ ] not done

:warning: :rocket: :white_check_mark:

[[CAN basics|CAN Bus Fundamentals]]
[Jump to the alerts](#1-alerts)

A sentence with a footnote.[^1]

[^1]: The footnote text.
````

</details>

A task list:

- [x] CAN interface ported
- [ ] Controllers ported

Emoji: :warning: :rocket: :white_check_mark: :construction:

A wiki link with custom text: [[CAN basics|CAN Bus Fundamentals]]

A link to a heading on this page: [Jump to the alerts](#1-alerts)

A sentence with a footnote.[^1]

[^1]: The footnote text.

## 10. Maps and 3D models

GitHub can draw GeoJSON as a map and ASCII STL as a 3D model.

<details>
<summary>Syntax</summary>

````markdown
```geojson
{ "type": "FeatureCollection", "features": [ ... ] }
```

```stl
solid name
  facet normal ...
  ...
endsolid name
```
````

</details>

```geojson
{
  "type": "FeatureCollection",
  "features": [
    {
      "type": "Feature",
      "properties": { "name": "Sample route" },
      "geometry": {
        "type": "LineString",
        "coordinates": [[-83.6995, 42.2995], [-83.6990, 42.3000], [-83.6985, 42.3005]]
      }
    }
  ]
}
```

```stl
solid tetrahedron
  facet normal 0 0 -1
    outer loop
      vertex 0 0 0
      vertex 0 1 0
      vertex 1 0 0
    endloop
  endfacet
  facet normal 0 -1 0
    outer loop
      vertex 0 0 0
      vertex 1 0 0
      vertex 0 0 1
    endloop
  endfacet
  facet normal -1 0 0
    outer loop
      vertex 0 0 0
      vertex 0 0 1
      vertex 0 1 0
    endloop
  endfacet
  facet normal 0.577 0.577 0.577
    outer loop
      vertex 1 0 0
      vertex 0 1 0
      vertex 0 0 1
    endloop
  endfacet
endsolid tetrahedron
```

---

## Not possible on GitHub

GitHub removes custom CSS (`<style>` tags, `style=` and `class=` attributes), JavaScript and iframes. Fonts, background colours and page layout can't be changed.
