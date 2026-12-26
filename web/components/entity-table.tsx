"use client";

import { Button } from "@moritzbrantner/ui/components/stable/button";
import {
  Table,
  TableBody,
  TableCell,
  TableHead,
  TableHeader,
  TableRow,
} from "@moritzbrantner/ui/components/stable/table";
import { Surface, SurfaceContent, SurfaceHeader, SurfaceTitle } from "@moritzbrantner/ui/shell";
import type { ReactNode } from "react";

import {
  type Field,
  type World,
  type WorldFrame,
  addEntity,
  components,
  maxEntities,
  removeEntity,
  showField,
} from "../lib/world";

const marked = "bg-primary/20";

/** Every column is one list of values, as Rust stores them. */
export function EntityTable(props: {
  world: World;
  frame: WorldFrame | undefined;
  /** The value that is being edited. */
  editing: Field | undefined;
  select(id: number): void;
  change(world: World): void;
  remove(world: World): void;
  notice: ReactNode;
}) {
  const { world, frame, editing, select, change, remove, notice } = props;
  const count = world.entities.length;
  return (
    <Surface aria-label="Entities" className="grid min-w-0 gap-4">
      <SurfaceHeader className="grid gap-3">
        <div className="flex flex-wrap items-center justify-between gap-2">
          <SurfaceTitle>All entities</SurfaceTitle>
          <div className="flex flex-wrap gap-2">
            <Button disabled={count >= maxEntities} onClick={() => change(addEntity(world))}>
              Add entity
            </Button>
            <Button
              variant="outline"
              disabled={count <= 1}
              onClick={() => remove(removeEntity(world))}
            >
              Remove entity {world.selected}
            </Button>
          </div>
        </div>
        <p className="max-w-prose text-sm text-muted-foreground">
          Each column is one list of values. An entity is only the number that finds its value in
          every list. Choose a row to change its values.
          {count <= 1 ? " The last entity cannot be removed." : null}
          {count >= maxEntities ? ` ${maxEntities} entities are the most this page shows.` : null}
        </p>
        {notice}
      </SurfaceHeader>
      <SurfaceContent className="grid min-w-0 gap-2">
        <p className="text-xs text-muted-foreground sm:hidden">
          Swipe the table sideways to see every column.
        </p>
        <div className="min-w-0 [&>[data-slot=table-container]]:max-h-96">
          <Table>
            <TableHeader>
              <TableRow>
                <TableHead rowSpan={2} className="sticky left-0 z-10 bg-card align-bottom">
                  Entity
                </TableHead>
                {components.map(({ label, values }) => (
                  <TableHead
                    key={label}
                    colSpan={values.length}
                    scope="colgroup"
                    className="border-l text-center"
                  >
                    {label}
                  </TableHead>
                ))}
                <TableHead
                  rowSpan={2}
                  className="border-l text-right align-bottom whitespace-nowrap"
                >
                  After {world.steps} {world.steps === 1 ? "step" : "steps"}
                </TableHead>
              </TableRow>
              <TableRow>
                {components.flatMap(({ label, values }) =>
                  values.map(([id, name], index) => (
                    <TableHead
                      key={id}
                      aria-label={name.length === 1 ? `${label} ${name}` : name}
                      className={`text-right ${index === 0 ? "border-l" : ""} ${id === editing ? marked : ""}`}
                    >
                      {name}
                    </TableHead>
                  )),
                )}
              </TableRow>
            </TableHeader>
            <TableBody>
              {world.entities.map((entity, index) => {
                const now = frame?.entities[index];
                const chosen = entity.id === world.selected;
                return (
                  <TableRow
                    key={entity.id}
                    data-state={chosen ? "selected" : undefined}
                    className="cursor-pointer tabular-nums"
                    onClick={() => select(entity.id)}
                  >
                    <TableCell className={`sticky left-0 z-10 ${chosen ? "bg-muted" : "bg-card"}`}>
                      <Button
                        variant={chosen ? "default" : "outline"}
                        aria-pressed={chosen}
                        className="min-h-10"
                      >
                        Entity {entity.id}
                      </Button>
                    </TableCell>
                    {components.flatMap(({ values }) =>
                      values.map(([id], place) => (
                        <TableCell
                          key={id}
                          className={`text-right ${place === 0 ? "border-l" : ""} ${id === editing ? marked : ""} ${id === editing && chosen ? "font-bold" : ""}`}
                        >
                          {showField(id, entity[id])}
                        </TableCell>
                      )),
                    )}
                    <TableCell className="border-l text-right whitespace-nowrap">
                      {now ? `${now.nowX}, ${now.nowY}` : null}
                    </TableCell>
                  </TableRow>
                );
              })}
            </TableBody>
          </Table>
        </div>
      </SurfaceContent>
    </Surface>
  );
}
