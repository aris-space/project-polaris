import { ExtensionContext } from "@foxglove/extension";

import { initMissionManagerPanel } from "./MissionManagerPanel";

export function activate(extensionContext: ExtensionContext): void {
  extensionContext.registerPanel({
    name: "Mission Manager (POLARIS)",
    initPanel: initMissionManagerPanel,
  });
}
