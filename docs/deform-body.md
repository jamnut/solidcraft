# Twist Body, Taper Body and Bend Body

Three tools change the shape of whole bodies:

- **Twist Body** turns a body progressively around an axis.
- **Taper Body** makes a body gradually smaller or larger along an axis.
- **Bend Body** curves a body around an axis.

You find them on the **Model** tab, in the **Modify** menu, under **Deform**. Each one adds a
feature to the History, which you can edit later like any other.

Contents: [The two modes](#the-two-modes) · [Working in the view](#working-in-the-view) ·
[Step by step](#step-by-step) · [Parameters](#parameters) · [Curve/Lattice Deform](#curvelattice-deform) ·
[Limits and troubleshooting](#limits-and-troubleshooting)

## The two modes

All three tools have a **Mode** menu with the same two choices.

| | Interactive (the default) | Explicit |
|---|---|---|
| Where the axis comes from | The tool places it on the body. You adjust it with on-screen gizmos or by typing. | You pick it from geometry you already have, such as a construction axis. |
| For Bend | The neutral plane is placed and adjusted the same way. | You pick the neutral plane too. |
| When the body changes | The axis moves with the body. | The axis stays with the geometry you picked. |
| Use it when | You are shaping by eye, or the deformation should stay with the body. | The axis must be in an exact place, or be shared with other features. |

The *neutral plane* is the layer of the body that keeps its length in a bend. Material on the side of
the axis gets shorter, and material on the other side gets longer.

**Switching modes.** While the dialog is open, each mode keeps its own values and picks, so you can
switch back and forth without losing anything. The first time you switch to Explicit, it starts from
the default values with no axis picked, and nothing is deformed until you pick one. The selected
bodies and the Tolerance are shared by both modes. **OK** stores only the mode you see. The other
mode's values are dropped.

## Working in the view

### Points

Drag the points on the body to change the values in the dialog. Rest the pointer on a point, and its
name appears for about two seconds.

| Tool | Point | Changes |
|---|---|---|
| Twist, Taper | On the small cross where the change starts | Start inset |
| Twist, Taper | On the small cross where it ends | End inset |
| Twist | On the ring around the zero | Twist rate |
| Twist | Directly on the axis | Zero position |
| Taper | On the ring around the end | End scale |
| Bend | On the small cross where the bend starts | Start inset |
| Bend | On the small cross where the bend ends | End inset |
| Bend | Just past the end of the bent line | Bend angle, or Bend radius if you bend by radius |
| Bend, by radius | In the centre of the circle | Bend radius |

Twist and Taper show their points in both modes. In Explicit mode, Bend shows only the points for the
start and end insets. It also draws the neutral plane, and the circle it is bent around with the bend
axis in the centre.

### The gizmo (Interactive)

The gizmo moves and tilts the axis of Twist and Taper, and the neutral plane of Bend. To open it, click
the axis line or the plane in the view, or open the **Axis** or **Neutral plane** section of the dialog.

| Part | What it does |
|---|---|
| Three arrows | Move the axis origin in one direction |
| Squares | Move the origin in two directions at once |
| Centre point | Moves the origin freely, in the plane of the screen |
| Two rings (Twist, Taper) | Tilt the axis around the origin |
| Three rings (Bend) | Turn the plane around the origin, about its length, its width and the direction it faces |

- The *origin* is the point the axis or plane passes through and tilts around. In Bend it is also the
  place that stays put. It starts in the middle of the body.
- The arrows always point along the body. Bend's rings turn with the plane, so one ring can change more
  than one of the tilt fields.
- Moving the origin along an axis that is not tilted does not change the shape. It only changes where
  a later tilt will turn.
- When you move the origin close to the middle of the body, or to one of its sides or ends, it snaps
  there.
- The gizmo goes away when you click anywhere else in the view, click another field of the dialog, use
  another point, or close the section. The click in the view does nothing else, so the body stays
  selected.
- While the gizmo is shown, a point that lies under its centre is hidden. It comes back when the gizmo
  goes away.
- **Reset axis** or **Reset plane**, in the section, puts it back through the middle without tilt. The
  button appears once it has been moved or tilted.
- Picking another **Direction** removes the tilt as well, but the origin stays where it is.
- While the **Direction** field is active, a click on Bend's plane picks what lies behind it.

### The neutral plane and the bend angle (Bend, Interactive)

The neutral plane is drawn as a faint sheet through the body, as it lies before the bend. Its centre is
the origin, marked with a small cross: the place that stays put. When you move the origin, the sheet
moves with it. The line along the body bends with it, and the point on its end sets the **Bend angle**:

- Drag the point away from the plane to bend the body that way, and to the other side to bend it the
  other way. A new bend starts at 10 degrees. At 0 the body is flat.
- The point runs along the curve that the end of the body takes. For a tight bend, drag it up and
  over the middle of the body.
- It stops before the body closes on itself or folds over on the inside of the bend.
- If you look straight down on the plane, the point has nowhere to go. Turn the view first.

A small cross on the bent line shows where the bend starts, and another one where it ends. Each has a
point on one of its arms. To bend only a part of the body, drag these points along the bent line. The
rest of the body stays straight. The bend angle does not change, so a shorter part is bent more
tightly.

### Keys

| Key | What it does |
|---|---|
| None | Angles move in steps of 5 degrees, and End scale in steps of 0.05. |
| Option while dragging (Alt on Windows and Linux) | Turns off these steps, and the axis origin's snapping. |
| Cmd while not dragging (Ctrl on Windows and Linux) | Hides the preview, so that you can select on the original body. |

Two preferences change these keys: **Alt / Option also frees manipulator arrows** and **Hide preview
for reselect**.

**Known issues.** Cmd (Ctrl) also turns off the steps during a drag, but if you still hold it when you
release the mouse button, the preview disappears until you let go of the key. Use Option (Alt) instead.
Do not use Cmd-Z (Ctrl-Z) to take back a change in the open dialog: it can undo the last step of the
History instead. Drag the point back or type the earlier value.

Because Cmd hides the preview, screenshot shortcuts that contain Cmd show the original body. On a Mac,
start the Screenshot app from Spotlight instead.

### The preview

While you drag or type, you see a fast, approximate preview. When the values have not changed for a
moment, SolidCraft calculates the exact shape and shows it instead. If the exact shape cannot be made,
the fast preview stays and the dialog shows the reason. In that case the feature is not ready yet,
although the picture looks right. See [Limits and troubleshooting](#limits-and-troubleshooting).

## Step by step

### Twist a body

1. Choose **Twist Body** and select one or more bodies.
2. The axis runs along the longest side of the body. For another direction, pick an axis, an edge or a
   sketch line under **Direction**.
3. Drag the point on the ring to set the **Twist rate**, the angle for each length in **Per**. The line
   below the fields shows how far the body turns in all.
4. To keep another place than the start still, drag the point on the axis along it. In the middle, the
   two ends turn in opposite directions. The ring goes with it.
5. To twist only part of the body, drag the points on the two small crosses along the axis.
6. To move or tilt the axis, click it and use the gizmo.
7. If the twist should start or end softly, change **Ease at start** and **Ease at end**.
8. Click **OK**.

### Taper a body

1. Choose **Taper Body** and select one or more bodies.
2. Pick a **Direction** if the taper should not run along the longest side.
3. Drag the point on the end ring towards the axis for a smaller end, or away from it for a larger one.
4. Drag the start and end points to taper only part of the body.
5. To keep one side of the body straight, click the axis and move it to that side.
6. To scale in one direction only, like a wedge, pick a direction under **Scale only along
   (optional)**.
7. Click **OK**.

### Bend a body

1. Choose **Bend Body** and select one or more bodies.
2. Pick a **Direction** if the bend should not run along the longest side.
3. The body is bent by 10 degrees to begin with. Drag the point on the end of the line to change that.
4. To bend it another way, or to choose which part stays in place, click the neutral plane and use the
   gizmo.
5. To bend only a part of the body, drag the start and end points along the bent line.
6. Click **OK**.

### Use an axis you already have

1. Start the tool, select the bodies and set **Mode** to **Explicit**.
2. Pick the **Axis**: an origin or construction axis, a straight edge or a sketch line. A round edge or
   a cylindrical face works too and gives its centre axis.
3. For Bend, also pick the **Neutral plane**: a plane, a flat face or a sketch line. It must be parallel
   to the axis, and the axis must not lie in it.
4. Set the remaining values and click **OK**.

## Parameters

The values accept units and expressions, as elsewhere in SolidCraft. Lengths are shown here in mm and
angles in degrees.

### All three tools

| Parameter | Mode | Default | What it does |
|---|---|---|---|
| **Bodies** | Both | None | The bodies to deform. Several bodies are deformed together, as if they were one. |
| **Mode** | – | Interactive | How the axis is set. See [The two modes](#the-two-modes). |
| **Direction** | Interactive | Longest side | The direction of the axis (Twist, Taper), or the way along the body that is bent (Bend). Only the direction of the pick counts, not its position. The field names the default, for example *Default (longest: Z)*. |
| **Axis** (pick) | Explicit | None | The axis to twist, taper or bend around. |
| **Tolerance** | Both | 0.005 mm | How closely the result must match the ideal shape. A larger value is easier to calculate. It is in the **Advanced** section, except in Bend's Explicit mode. |

If no direction is picked, the longest side is chosen when you click OK. It stays the same afterwards,
even if another side becomes the longest.

An axis or plane that is stored as plain numbers appears as **Custom Axis** or **A fixed plane**. You can
clear it and pick another.

### Twist and Taper

| Parameter | Mode | Default | What it does |
|---|---|---|---|
| **Start inset** | Both | 0 mm | How far inside the first end of the body the change starts. |
| **End inset** | Both | 0 mm | How far inside the other end it stops. |
| **Twist rate** (Twist only) | Both | 90 deg | How far the body turns for each length in **Per**. A negative angle turns the other way. |
| **Per** (Twist only) | Both | 1, 10, 100, … | The length the rate is given for. See [Rate and zero](#rate-and-zero-twist). |
| **Zero position (%)** (Twist only) | Both | 0 | The place that does not turn: 0 is the start of the twist, 50 its middle, 100 its end. |
| **Zero (optional)** (Twist only) | Explicit | None | Pick the place that does not turn instead. |
| **Start limit (optional)**, **End limit (optional)** (Twist only) | Explicit | None | Places to measure the insets from, instead of the ends of the body. |
| **Align to (optional)** (Twist only) | Explicit | None | Pick a line to turn the body into line with. It sets the twist rate. See [Align to](#align-to-twist). |
| **Side to align (optional)** (Twist only) | Explicit | The widest side | The side of the body that is lined up. |
| **End scale** (Taper only) | Both | 0.5 | The size of the end compared with the start. 0.5 is half the size, 1 is no change, 2 is double. It must be above zero. |
| **Scale only along (optional)** (Taper only) | Both | None | Scales in this one direction only. With nothing picked, both directions across the axis are scaled. |
| **Ease at start** | Both | Even (G0) | How the change begins. See below. |
| **Ease at end** | Both | Even (G0) | How the change stops. See below. |

Before the start, the body stays as it was, or for a twist with another zero, at the angle it has at
the start. Past the end, it keeps the full change: a twisted body
continues at the angle it has there, and a tapered body continues at the end scale. The exception is a
**Formula** that is not 0 at the start: the body before the start then takes the change it begins with.

**The Ease menus**

| Choice | Effect |
|---|---|
| **Even (G0)** | The change starts or stops at once. This can leave a visible crease. |
| **Tangent (G1)** | The change starts or stops gradually, without a crease. |
| **Curvature (G2)** | Softer still. Reflections also run smoothly across the transition. |

**The Axis section (Interactive only)**

The section is closed at first, and SolidCraft remembers whether you left it open. Its title changes to
**Axis (moved)** when the axis has been moved or
tilted.

| Parameter | Default | What it does |
|---|---|---|
| **Axis offset X**, **Y**, **Z** | 0 mm | Moves the axis origin away from the middle of the body. |
| **Axis tilt about …** (two fields) | 0 deg | Tilts the axis around its origin. The two fields are named after the two directions square to the axis. For an axis along Z they are X and Y. |
| **Reset axis** | – | Sets all five values back to zero. |

If the axis does not run along X, Y or Z, some or all of these fields are numbered 1, 2 and 3 instead.
Number 3 is the direction of the axis itself.

**The Advanced section**

The section is closed at first. Its title changes to **Advanced (formula)** when a formula is set.

| Parameter | Mode | Default | What it does |
|---|---|---|---|
| **Formula in u** | Both | Empty | Describes how the change is spread along the axis. It replaces both Ease menus. |
| **Tolerance** | Both | 0.005 mm | See [All three tools](#all-three-tools). |

In the formula, `u` runs from 0 at the start to 1 at the end. The result is the share of the full change
at that place: 0 is no change, and 1 is the full Angle or End scale.

| Formula | Result |
|---|---|
| `u` | An even change, the same as Even (G0) |
| `u^2` | Starts slowly and gets stronger towards the end |
| `(2*u - 1)^3` | For Twist: the middle stays almost still, and the two ends turn in opposite directions |

You can use `sin`, `cos`, `tan`, `exp`, `ln`, `log`, `sqrt`, `sinh`, `cosh`, `tanh`, `atan`, `asinh`,
`pow` and `^`. Plain numbers inside `sin`, `cos` and `tan` are degrees.

#### Rate and zero (Twist)

A twist is set by its rate: how far it turns for each length along the axis, for example 90 degrees per
100 mm. The length in **Per** starts at the power of ten closest to the length of the body: 100 mm for a
body of 120 mm, and 1000 mm for one of 750 mm. You can type any other length. It is a fixed value after
that. If the body gets longer later, the rate stays the same and the longer body turns further.

- **How far it turns in all** is shown below the fields. It depends on the length that is twisted, so an
  inset makes it smaller.
- **The zero** is the place that does not turn. Moving it does not change the shape, it only turns the
  finished body around the axis.
- **Ease and formula** change how the turn is spread along the axis, not how far the body turns in all.
  With a formula that does not run from 0 to 1, the total is different.

In Explicit mode you can also pick the zero and the two limits. Each can be a plane or flat face square
to the axis, an edge or line that is square to it, or a point. A picked zero may also lie outside the
part that is twisted.

A twist that was saved with one angle for the whole body still opens and works that way. It has only
the **Angle**, which is how far its end is turned, and no zero. Its ring is at the end.

#### Align to (Twist)

In Explicit mode, the twist can turn the body until it lines up with something else, such as the part it
is joined to. Pick a line under **Align to**: a straight edge, a construction axis or a sketch line. The
twist rate is then worked out for you, and the dialog shows it. If the line moves later, the twist
follows.

- **Which end lines up:** the end of the twist that the line is at, or past. A line between the two ends
  only gives the direction. Then the end that is further from the zero lines up.
- **What is lined up:** the direction in which the body is widest across the axis, before the twist. A
  body that does not stand along X, Y and Z, or one that is as wide as it is high, may need another
  side. Pick an edge or a line that runs along it under **Side to align**.
- **How far it turns:** by the smallest turn that makes the two parallel, never more than 90 degrees at
  that end. The other end can turn further if the zero is closer to the end that lines up.

In the view, the thin line on the ring is the side before the twist, and the highlighted line shows
where it is turned to.

The line cannot run along the axis.

### Bend

| Parameter | Mode | Default | What it does |
|---|---|---|---|
| **Set bend by** | Interactive | Angle | **Angle** or **Radius**. With Radius, the view also shows the circle that the plane is bent around, with the bend axis in its centre. |
| **Bend angle** | Interactive | 10 deg | How far the bend turns from its start to its end. 0 is flat. A negative angle bends the other way. A full turn (360) is not possible, 355 is. |
| **Bend radius** | Interactive | – | Instead of the angle, if **Set bend by** is Radius. A negative radius bends the other way. |
| **Start inset** | Both | 0 mm | How far inside the body the bend starts, measured along the neutral plane. |
| **End inset** | Both | 0 mm | How far inside the body the bend ends. |
| **Neutral plane** (pick) | Explicit | None | The plane that keeps its length. |

Below the angle or radius, the dialog shows the other measure for information: the radius for an angle, and the angle for
a radius. Switching between them keeps the shape.

The choice matters when the body gets longer later. With an angle, it bends more gently and its ends
keep their directions. With a radius, it is bent further round.

**The Neutral plane section (Interactive only)**

It works like the [Axis section](#twist-and-taper) of Twist and Taper. Its title changes to **Neutral
plane (moved)** when the plane has been moved or tilted.

| Parameter | Default | What it does |
|---|---|---|
| **Plane offset X**, **Y**, **Z** | 0 mm | Moves the plane's origin away from the middle of the body. Along the body, this chooses the part that stays in place. Out of the plane, it chooses the layer that keeps its length. |
| **Plane tilt about X**, **Y**, **Z** | 0 deg | Turns the plane around its origin. About the length of the body, this chooses the way it bends. Within the plane, it gives a bend at a slant, like a curled ribbon. |
| **Reset plane** | – | Sets all six values back to zero. |

To begin with, the plane faces the direction in which the body is thinnest, so a strip bends the easy
way.

Outside the insets the body runs on straight, in line with the bend. In Interactive mode the part that
holds the plane's origin stays where it is, also when that part is straight. In Explicit mode the bend
axis must lie over the part that bends. Bend has no Ease menus.

## Curve/Lattice Deform

**Curve/Lattice Deform** is a fourth tool in the same menu, and newer than the other three. It has two
parts, which you can use alone or together:

- **Guide curves** bend the bodies along curves you have drawn. They are applied first.
- The **lattice** is a box of points around the bodies. Move the points, and the bodies follow them
  smoothly. It is applied on top of the curves.

To use the lattice:

1. Start **Curve/Lattice Deform** and click a body. The lattice appears. To add another body, set
   **Click selects** to **Bodies**, click it, and set it back to **Points**.
2. Click a point. **Shift**-click adds a point, **Cmd**-click (Ctrl on Windows and Linux) adds or
   removes one. Drag over an empty place to select every point in the box or lasso. This takes the
   points at the back too.
3. Drag the gizmo. Its arrows, small squares and centre ball move the points, and its rings turn
   them. The small box past each arrow scales in that direction, and the larger box beside the gizmo
   scales in all three. A single point can only be moved, unless soft selection is on.
4. Press **OK**. Calculating the exact shape can take several seconds, or longer on a detailed body.

| Setting | What it does |
|---|---|
| **Undo**, **Redo** | Go back and forward through the changes in this dialog. There are no keys for them yet. |
| **Points along X, Y, Z** | The number of points in each direction, 4 to 16. More points give finer control, fewer give broader shapes. The shape is kept as closely as the new lattice allows. |
| **Reset selected**, **Reset all** | Put the points back where they started. **OK** still works after that: the feature stays in the timeline and leaves the body as it was. |
| **Soft selection** | The points around the selected ones follow in part, less the farther away they are. They turn from blue to orange: pale where they follow a little, strong where they follow a lot. With this on, a single point can also be turned and scaled. |
| **Measured in** | Whether the influence counts lattice **Steps** or **Distance** in mm. |
| **Influence** | How far it reaches. |
| **Falloff** | How it fades: **Smooth**, **Linear**, or **Even** (everything in reach follows fully). |
| **Limit to** | Which points may follow: **Everywhere**, only those on the **Same side** of the lattice, or only those in the **Same X, Y or Z layer** as a selected point. |
| **Saved selections** | **Save selection** keeps the selected points under the name you type, or the next free one. Click a saved name to select its points again. They are saved with the feature. |
| **Tolerance** (Advanced) | How closely the result follows the exact shape. |
| **Update exact shape** | Calculates the exact shape now, without closing the dialog. Until then you see a fast preview. |

### Guide curves

Guide curves bend the body along lines you have drawn, such as a spine with limbs. Draw them first, as
open curves in a sketch that runs through the body. Lines, arcs and splines all work.

1. In **Curve/Lattice Deform**, click the **Guide curves** field (or set **Click selects** to **Curves**) and
   click the sketch curves.
2. Pick a curve in the list. Its pivots show in the view as diamonds, and the selected one has two
   handles: the orange dial sets how far it bends, the blue ring which way.
3. Drag a diamond to move the pivot along the curve.
4. To make a curve follow another one, drag it onto that curve in the list. Drop it below the list to
   detach it.
5. To reuse a pivot or a whole curve, right-click it and choose **Copy** (see below).
6. To name a curve, right-click it and choose **Rename**. Names are saved with the feature.

| Setting | What it does |
|---|---|
| **Hide lattice** | Hides the lattice's points and lines while you work on the curves. The shape stays the same. |
| **Curves** | Click to select, drag to attach, cross to remove. The numbers are the bends. |
| **Pivots** | The places where the curve bends. **Add pivot** adds one, the cross removes one. |
| **Mode** | **Curl** spreads the bend evenly from the pivot to the end of the curve. **Hinge** bends within a set width. |
| **Bend** | How far it bends in all, in degrees. |
| **Twist** | How far the part is turned round the curve in all, in degrees. Together with a bend it makes a spiral. |
| **Taper to** | The size the part reaches: 50 % is half as large, 200 % twice. It changes along the curve like the bend: evenly to the end with **Curl**, within the hinge width with **Hinge**. |
| **Taper width**, **height**, **length** | What the taper changes, seen from the curve: width is sideways in the sketch plane, height is up from it, and length is along the curve. |
| **Position** | Where the pivot is, from the start of the curve to its end. An attached curve starts where it is attached. |
| **Direction** | Which way it bends. 0° is up from the sketch plane, 90° is sideways in it, and 180° is down. |
| **Hinge width** | The length the hinge bends over. |
| **Moves** | Whether the part towards the end or towards the start of the curve moves. Only for curves that are not attached. |
| **Reset curve**, **Reset all curves** | Back to one flat pivot. |
| **Save curve deform…**, **Load curve deform…** | Keep the bends of all curves in a file, and use them again (see below). |

An attached curve is twisted and tapered along with the place it is attached to. Tapers of several
pivots multiply. Twist and taper have no handles in the view, only the sliders.

The curves act first, and points you have moved keep their offsets on top. The body follows if you
change the sketch later.

Where the preview is **red**, the shape folds over itself and cannot be built. Move those points back
until the red is gone.

#### Copy and paste

Right-click a curve or a pivot, in the list or in the view.

- A **pivot** pasted on a curve is added at the same position, or replaces the pivot that is there.
- A **pivot** pasted on another pivot replaces its values, except its position.
- A **curve** pasted on another curve replaces all of that curve's pivots. You are asked first, and
  **Undo** brings them back.

There are three ways to paste. The difference matters when two parts face each other, like wings:

| Paste | Result on the opposite wing |
|---|---|
| **Paste** | The same values. A bend straight up or down looks the same on both wings, but a sideways bend or a twist goes the opposite way. |
| **Paste Mirrored** | The mirror image, also with sideways bends and twists. |
| **Paste Inverse** | The opposite of the mirror image: one wing up, the other down. |

**Paste Mirrored** and **Paste Inverse** also work when the two curves are drawn in opposite
directions, or when one curve runs through both wings. For that, copy a pivot and paste it on the
same curve: it goes to the other end.

#### Save and load curve deforms

**Save curve deform…** writes the pivots of all curves to a file, so you can build a library of poses.
**Load curve deform…** reads one back.

- Curves are matched by **name**, so give them names such as "Left arm" before you save. Capitals do not
  matter. The order of the curves and what they are attached to do not matter either.
- A curve whose name is in the file gets the saved pivots in place of its own. Other curves keep
  theirs. The dialog tells you which names in the file had no match.
- **Undo** takes the whole load back.
- Bends, twists and tapers are kept as they are, and positions and hinge widths as a share of the
  curve. So a pose also fits a larger or smaller body.
- The lattice, the sketches and the attachments are not in the file. A curve drawn from the other end
  also bends from the other end.

## Limits and troubleshooting

**"surface deformation fit exceeded sample budget before reaching certified tolerance"**
The exact shape could not be calculated closely enough. Set a larger **Tolerance**, for example 0.02 mm.
If that is not enough, try 0.05 mm. Detailed bodies and strong deformations need this more often.

**"Enter a bend angle or a radius other than 0"**
In Bend, a field is empty or cannot be read, or the radius is 0. For a flat body, set the bend by angle
and enter 0.

**"the start and end insets leave nothing of the bodies' … mm"**
Together, the insets are as long as the body or longer. Reduce **Start inset** or **End inset**.

**"a picked place must be a plane or line square to the twist's axis, or a point"**
In Twist, a picked zero or limit runs at a slant to the axis. Pick a plane or line square to it, or a
point.

**"both limits are on the same side of the bend axis"**
In Bend's Explicit mode, the picked axis does not lie over the part that bends. Reduce **Start inset** or
**End inset**, or pick another axis.

**"the direction to scale along runs along the axis"**
In Taper, **Scale only along** must point across the axis. Pick another direction.

**Nothing happens in Explicit mode**
Pick an **Axis**. For Bend, also pick a **Neutral plane**.

**The bent body runs into itself**
A long body with a small bend radius can bend all the way round and overlap itself. The tool does not
clean this up. Reduce **Bend angle**, or increase the radius. A body closes to a full circle when its length is about 6.3
times the bend radius.

**A sketch cannot be placed on a deformed face**
Sketches need a flat face. Many faces are curved after a deformation. The flat end faces of a twisted
or tapered body usually stay flat if the axis is not tilted.

**A fillet, chamfer or shell fails after a deformation**
Fillets and chamfers usually work after a deformation, also at the foot of a round boss and at the rim
of a hole. These can still fail:

- edges of a boss that hangs over the side of a plate
- a large fillet that runs into a hole or another edge
- a shell, most often after a bend

Try a smaller radius, or put the fillet or shell before the deformation in the History.
