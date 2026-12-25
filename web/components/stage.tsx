"use client";

import { Button } from "@moritzbrantner/ui/components/stable/button";
import { useShowcaseTheme } from "@moritzbrantner/ui/shell";
import { type PointerEvent, useEffect, useRef, useState } from "react";

import { type Camera, orbit, pan, steer, zoom } from "../lib/camera";
import { type Draw, drawWires } from "../lib/draw";
import type { Scene } from "../lib/scenes/scene";

type Renderer<Frame> = { name: string; onGpu: boolean; draw: Draw<Frame> };

/** Shows one frame of a scene and lets the visitor look around. */
export function Stage<Frame>(props: { scene: Scene<Frame>; frame: Frame; label: string }) {
  const { scene, frame, label } = props;
  const box = useRef<HTMLDivElement>(null);
  const gpu = useRef<HTMLCanvasElement>(null);
  const flat = useRef<HTMLCanvasElement>(null);
  const dark = useShowcaseTheme() === "dark";
  const [camera, setCamera] = useState(scene.camera);
  const [size, setSize] = useState({ width: 0, height: 0 });
  const [renderer, setRenderer] = useState<Renderer<Frame>>();
  const pointers = useRef(new Map<number, { x: number; y: number; pans: boolean }>());

  useEffect(() => {
    const observer = new ResizeObserver(([entry]) => {
      const ratio = Math.min(devicePixelRatio, 2);
      const { width, height } = entry!.contentRect;
      setSize({ width: Math.round(width * ratio), height: Math.round(height * ratio) });
    });
    observer.observe(box.current!);
    return () => observer.disconnect();
  }, []);

  useEffect(() => {
    let left = false;
    let free: (() => void) | undefined;
    scene.onGpu(gpu.current!).then(
      (target) => {
        free = target.free;
        if (left) free();
        else setRenderer({ name: scene.gpuName, onGpu: true, draw: target.draw });
      },
      () => !left && setRenderer(withoutGpu(scene, flat.current!)),
    );
    return () => {
      left = true;
      free?.();
    };
  }, [scene]);

  useEffect(() => {
    if (!renderer || size.width === 0) return;
    const canvas = renderer.onGpu ? gpu.current! : flat.current!;
    // Setting the size clears a canvas, so only do it when it changed.
    if (canvas.width !== size.width) canvas.width = size.width;
    if (canvas.height !== size.height) canvas.height = size.height;
    try {
      // A narrow picture needs more distance to show the same width.
      const away = Math.max(1, (1.3 * size.height) / size.width);
      renderer.draw(frame, { ...camera, radius: camera.radius * away }, dark);
    } catch (cause) {
      if (!renderer.onGpu) throw cause;
      setRenderer(withoutGpu(scene, flat.current!));
    }
  }, [renderer, frame, camera, dark, size, scene]);

  // React listens to the wheel passively, which would scroll the page as well.
  useEffect(() => {
    const element = box.current!;
    const turn = (event: WheelEvent) => {
      event.preventDefault();
      setCamera((current) => zoom(current, Math.exp(event.deltaY * 0.0012)));
    };
    element.addEventListener("wheel", turn, { passive: false });
    return () => element.removeEventListener("wheel", turn);
  }, []);

  function press(event: PointerEvent<HTMLDivElement>) {
    if (event.button !== 0 && event.button !== 2) return;
    event.currentTarget.setPointerCapture(event.pointerId);
    pointers.current.set(event.pointerId, {
      x: event.clientX,
      y: event.clientY,
      pans: event.button === 2 || event.shiftKey,
    });
  }

  function move(event: PointerEvent<HTMLDivElement>) {
    const known = pointers.current;
    const before = known.get(event.pointerId);
    if (!before) return;
    const [dx, dy] = [event.clientX - before.x, event.clientY - before.y];
    const other = [...known].find(([id]) => id !== event.pointerId)?.[1];
    const distance = (to: { x: number; y: number }) =>
      other ? Math.max(1, Math.hypot(to.x - other.x, to.y - other.y)) : 1;
    const now = { ...before, x: event.clientX, y: event.clientY };
    known.set(event.pointerId, now);
    setCamera((current: Camera) => {
      // Two fingers move and pinch. Each of them brings half of the movement.
      if (other) return zoom(pan(current, dx / 2, dy / 2), distance(before) / distance(now));
      return before.pans ? pan(current, dx, dy) : orbit(current, -dx * 0.3, dy * 0.26);
    });
  }

  const release = (event: PointerEvent) => void pointers.current.delete(event.pointerId);

  return (
    <div className="grid gap-2">
      <div
        ref={box}
        role="application"
        aria-label={`${label}. Drag to turn, hold Shift to move, use the wheel or plus and minus to zoom, arrow keys to turn.`}
        tabIndex={0}
        className="relative h-80 sm:h-[min(62vh,34rem)] cursor-grab touch-pan-y overflow-hidden rounded-lg border active:cursor-grabbing"
        onPointerDown={press}
        onPointerMove={move}
        onPointerUp={release}
        onPointerCancel={release}
        onLostPointerCapture={release}
        onContextMenu={(event) => event.preventDefault()}
        onDoubleClick={() => setCamera(scene.camera)}
        onKeyDown={(event) => {
          const next = event.key === "r" ? scene.camera : steer(camera, event.key);
          if (!next) return;
          event.preventDefault();
          setCamera(next);
        }}
      >
        <canvas ref={gpu} hidden={!renderer?.onGpu} className="absolute inset-0 size-full" />
        <canvas ref={flat} hidden={renderer?.onGpu} className="absolute inset-0 size-full" />
      </div>
      <div className="flex items-center justify-between gap-2 text-sm text-muted-foreground">
        <div className="grid gap-0.5">
          <span className="pointer-coarse:hidden">
            Drag or use the arrow keys to turn, scroll to zoom, hold Shift and drag to move
          </span>
          <span className="hidden pointer-coarse:inline">
            Drag sideways to turn, use two fingers to zoom and move
          </span>
          <span data-renderer>{renderer ? `Drawn by ${renderer.name}` : "Starting"}</span>
        </div>
        <Button variant="outline" className="shrink-0" onClick={() => setCamera(scene.camera)}>
          Reset camera
        </Button>
      </div>
    </div>
  );
}

function withoutGpu<Frame>(scene: Scene<Frame>, canvas: HTMLCanvasElement): Renderer<Frame> {
  const draw = drawWires(canvas);
  return {
    name: "Canvas 2D",
    onGpu: false,
    draw: (frame, camera, dark) => draw(scene.wires(frame), camera, dark),
  };
}
