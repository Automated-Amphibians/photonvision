# Camera Focusing

## Prepare Camera
:::{warning}
Refocusing your camera **will** make your calibration inaccurate, make sure to recalibrate after focusing.
:::
To ensure that your camera is focused properly, mount it to a secure surface and ensure it does not move drastically. Point your camera at a detailed surface like a calibration board, and make sure that it not too close to the camera.

## Using Focus Mode

Show the camera a ChArUco calibration board or a printed 36h11 AprilTag. Prop it up so that it stays still (holding it by hand is not steady enough), about as far away as the targets you care about, and large enough in the image that its markers are at least 25 pixels wide.

- In the Cameras tab, turn on Focus Mode. If no target is found, turn the lens until the image looks roughly sharp.
- Turn the lens a little, then take your hand away. Once the target has been still for a second, the *Edge width* is updated. **Lower is sharper.** The bar shows how far along the next reading is, and the text below the number how old the current one is.
- Keep going in the same direction until the reading gets worse than your best, then turn back until it says *Sharpest so far*.
- Lock the lens in place, using glue if desired, and check that the reading didn't change.

Edge width measures how abruptly the markers' borders go from black to white, so it isn't affected by what else is in view and hardly by lighting. It can only be compared while the camera, target and resolution stay the same; if the target moves, the best reading starts over.

:::{note}
The *Scene score* measures the detail in the entire image, so it also changes with lighting, camera gain and anything that moves. Only use it if you can't use a target.
:::

```{image} images/focusModeExample.png
:scale: 50%
```
