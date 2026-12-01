import { ExtensionContext } from "@foxglove/extension";

import { initStartupPanel } from "./StartupPanel";

export function activate(extensionContext: ExtensionContext): void {
  extensionContext.registerPanel({ name: "Start-up (POLARIS)", initPanel: initStartupPanel });
}
