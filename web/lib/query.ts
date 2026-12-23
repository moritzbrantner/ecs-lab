"use client";

import { useSearchParams } from "next/navigation";

export type Query = Record<string, string | undefined>;

/** The page's query, plus a setter that adds a history entry or replaces the current one. */
export function useQuery(): [URLSearchParams, (query: Query, mode: "push" | "replace") => void] {
  const current = useSearchParams();
  return [new URLSearchParams(current), writeQuery];
}

function writeQuery(query: Query, mode: "push" | "replace") {
  const entries = Object.entries(query).filter((entry): entry is [string, string] => !!entry[1]);
  const search = new URLSearchParams(entries).toString();
  const url = window.location.pathname + (search && `?${search}`);
  if (url === window.location.pathname + window.location.search) return;
  window.history[mode === "push" ? "pushState" : "replaceState"](null, "", url);
}
