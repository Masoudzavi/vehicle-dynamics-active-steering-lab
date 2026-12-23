# Design

## Task and reader

A reader with basic control knowledge changes one physical quantity and watches the motion and signals
respond, including where the model stops being credible. Desktop first; fully usable at 390 px.

## Direction

An instrument panel for an engineering study: flat navy planes, thin rules, numbers in monospace, colour
only for data and state. It continues the look of the author's adaptive cruise control lab. No
illustration, gradients or decorative motion.

## Tokens

Defined once in `site/css/tokens.css`. Dark is the default; light follows the system setting or the toggle.

| Role | Dark | Light |
| --- | --- | --- |
| page | `#0a1220` | `#f3f6fb` |
| surface | `#111c2e` | `#ffffff` |
| text / secondary | `#e9eef6` / `#9fb0c6` | `#0f1b2d` / `#4a586b` |
| accent, links | `#338ced` / `#7ab8f5` | `#1757ac` |
| series 1, 2, 3 | `#338ced` `#e76624` `#00a888` | `#257de0` `#d9570f` `#00977a` |
| warning (amber) | `#f2b84b` | `#8a5a00` |
| failure | `#ff8a80` | `#b3261e` |

The series sets pass the colour-vision and contrast checks on their surfaces. Order is fixed by meaning:
1 is the primary or front quantity, 2 the rear or comparison, 3 a third. Amber and red are only for
state, always with words.

## Type

`Segoe UI Variable Display` / system sans for headings, system sans for text, `Cascadia Mono` /
system monospace with tabular figures for numbers. No web fonts are downloaded.

## Layout

- Header: title, lab navigation, theme toggle. Labs not yet built are listed as planned, not linked.
- Lab page: the question as heading, then controls beside views (controls above on narrow screens),
  a row of readouts, plots as small multiples with one axis each, then explanation.
- One primary action per screen. 44 px minimum targets. Visible focus.

## Charts

SVG, 2 px lines, recessive grid, direct axis labels with units, crosshair with values on hover and
keyboard, a table view. Zero is drawn. Envelope limits are drawn as labelled dashed lines.

Research figures are static SVG on the dark surface in both themes, with the plotted numbers as CSV.

## Mathematics

Native MathML, so no math library is vendored.

## Motion

Only the vehicle moving along its path, started by the reader, and off under reduced motion.

## Access

Text reaches 4.5:1 and control borders 3:1 in both themes. Charts take keyboard focus, read out values with
the arrow keys and offer the numbers as a table. Boxes that scroll take focus. Nothing is loaded from
another server; the site runs from any local web server.
