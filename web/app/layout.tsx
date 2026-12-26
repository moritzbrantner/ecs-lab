import { labCatalog, showcaseMetadata, showcaseThemeScript } from "@moritzbrantner/ui/server";
import type { Metadata } from "next";
import type { ReactNode } from "react";

import { SiteFrame } from "../components/site-frame";
import "./globals.css";

export const metadata: Metadata = showcaseMetadata(labCatalog, "ecs-lab");

export default function RootLayout({ children }: { children: ReactNode }) {
  return (
    <html lang="en" className="dark" suppressHydrationWarning>
      <head>
        <script dangerouslySetInnerHTML={{ __html: showcaseThemeScript }} />
      </head>
      <body>
        <SiteFrame>{children}</SiteFrame>
      </body>
    </html>
  );
}
