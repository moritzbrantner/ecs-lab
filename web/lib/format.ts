export const formatCount = (value: number) => new Intl.NumberFormat("en").format(value);

export const messageOf = (cause: unknown) =>
  cause instanceof Error ? cause.message : String(cause);
