import { SettingsTreeNodes, Topic } from "@foxglove/extension";

import { analyzeMission, formatArea, formatDistance, formatLatLon } from "./geo";
import { Config, HEADING_SCHEMAS, MAX_SOURCES, POSITION_SCHEMAS } from "./types";

/** Topics whose schema we can decode a lat/lon from (NavSatFix / LocationFix). */
export function positionTopics(topics: readonly Topic[]): string[] {
  return topics
    .filter((t) => POSITION_SCHEMAS.includes(t.schemaName))
    .map((t) => t.name)
    .sort();
}

export function buildSettingsNodes(config: Config, topics: readonly Topic[]): SettingsTreeNodes {
  const items = positionTopics(topics);
  const topicWarning = (topic: string): string | undefined => {
    if (topic.length === 0 || topics.length === 0) {
      return undefined;
    }
    const t = topics.find((x) => x.name === topic);
    if (!t) {
      return "Topic not available (yet)";
    }
    if (!POSITION_SCHEMAS.includes(t.schemaName)) {
      return `Unsupported type ${t.schemaName} — use NavSatFix or LocationFix`;
    }
    return undefined;
  };

  const headingItems = topics
    .filter((t) => HEADING_SCHEMAS.includes(t.schemaName))
    .map((t) => t.name)
    .sort();
  const headingWarning = (topic: string): string | undefined => {
    if (topic.length === 0 || topics.length === 0) {
      return undefined;
    }
    const t = topics.find((x) => x.name === topic);
    if (!t) {
      return "Topic not available (yet)";
    }
    if (!HEADING_SCHEMAS.includes(t.schemaName)) {
      return `Unsupported type ${t.schemaName} — use Odometry, PoseStamped or Imu`;
    }
    return undefined;
  };

  const m = config.mission;
  const a = analyzeMission(m);

  return {
    map: {
      label: "Map",
      icon: "Map",
      fields: {
        basemap: {
          label: "Base map",
          input: "select",
          value: config.basemap,
          options: [
            { label: "Street (OpenStreetMap)", value: "osm" },
            { label: "Satellite (Esri)", value: "satellite" },
            { label: "Custom tile URL", value: "custom" },
          ],
        },
        customTileUrl:
          config.basemap === "custom"
            ? {
                label: "Tile URL",
                input: "string",
                value: config.customTileUrl,
                placeholder: "http://host/tiles/{z}/{x}/{y}.png",
                help: "XYZ tile template, e.g. a local tile server for offline use in the field",
              }
            : undefined,
      },
    },
    vehicle: {
      label: "Vehicle position",
      icon: "Points",
      actions: [
        {
          type: "action",
          id: "add-source",
          label: "Add source",
          icon: "Add",
          display: "inline",
          disabled: config.sources.length >= MAX_SOURCES,
        },
        { type: "action", id: "clear-trail", label: "Clear trail", icon: "Clear" },
      ],
      fields: {
        trailStyle: {
          label: "Trail",
          input: "select",
          value: config.trailStyle,
          options: [
            { label: "Points + thin line", value: "points+line" },
            { label: "Points only", value: "points" },
            { label: "Line only", value: "line" },
          ],
          help: "Points show every stored fix, so jumps between estimates stay visible (like the Foxglove Map panel)",
        },
        vehicleHistoryMode: {
          label: "History",
          input: "select",
          value: config.vehicleHistoryMode,
          options: [
            { label: "All points", value: "all" },
            { label: "Last N points", value: "last" },
          ],
          help: "“All points” keeps the whole trail since the panel started (or since the last seek / Clear trail)",
        },
        vehicleHistory:
          config.vehicleHistoryMode === "last"
            ? {
                label: "Points to keep",
                input: "number",
                value: config.vehicleHistory,
                min: 0,
                max: 100000,
                step: 100,
                help: "Number of past positions kept for the trail (0 = marker only)",
              }
            : undefined,
        vehicleMinSpacing: {
          label: "Min. point spacing (m)",
          input: "number",
          value: config.vehicleMinSpacing,
          min: 0,
          max: 50,
          step: 0.1,
          precision: 2,
          help: "Skip new trail points closer than this to the previous one — filters GNSS jitter while the vehicle is still",
        },
        followVehicle: {
          label: "Follow vehicle",
          input: "boolean",
          value: config.followVehicle,
          help: "Follows the primary source (the first visible one)",
        },
      },
      children: Object.fromEntries(
        config.sources.map((src, i) => [
          src.id,
          {
            label: `${i === 0 ? "★ " : ""}${src.label || src.topic || "new source"}`,
            visible: src.visible,
            defaultExpansionState: src.topic ? "collapsed" : "expanded",
            actions: [
              ...(i > 0
                ? [{ type: "action" as const, id: "make-primary", label: "Make primary", icon: "Star" as const }]
                : []),
              ...(config.sources.length > 1
                ? [{ type: "action" as const, id: "remove-source", label: "Remove", icon: "Delete" as const }]
                : []),
            ],
            fields: {
              topic: {
                label: "Topic",
                input: "autocomplete",
                value: src.topic,
                items,
                placeholder: "/gps/filtered/global",
                help: "sensor_msgs/NavSatFix or foxglove.LocationFix",
                warning: topicWarning(src.topic),
              },
              headingTopic: {
                label: "Heading topic",
                input: "autocomplete",
                value: src.headingTopic,
                items: headingItems,
                placeholder: "/odometry/filtered/global",
                help:
                  "Orientation for the arrow: nav_msgs/Odometry, PoseStamped or Imu, ENU (yaw 0 = east). " +
                  "Empty = dot. A heading older than 3 s also shows a dot.",
                warning: headingWarning(src.headingTopic),
              },
              label: { label: "Label", input: "string", value: src.label, placeholder: "e.g. EKF, RTK, SBL" },
              color: { label: "Color", input: "rgb", value: src.color },
              visible: { label: "Visible", input: "boolean", value: src.visible },
            },
          },
        ]),
      ),
    },
    gnss: {
      label: "GNSS start point",
      icon: "World",
      fields: {
        gnssTopic: {
          label: "GNSS fix topic",
          input: "autocomplete",
          value: config.gnssTopic,
          items,
          placeholder: "/fix",
          help: "Used by “Start from GNSS”",
          warning: topicWarning(config.gnssTopic),
        },
        showGnss: { label: "Show live GNSS fix", input: "boolean", value: config.showGnss },
      },
    },
    mission: {
      label: "Mission",
      icon: "Timeline",
      actions: [{ type: "action", id: "clear-mission", label: "Clear mission", icon: "Delete" }],
      fields: {
        mode: {
          label: "Mode",
          input: "toggle",
          value: config.mode,
          options: [
            { label: "Plan", value: "plan" },
            { label: "Watch", value: "watch" },
          ],
          help: "Watch = view only: the mission is locked, the vehicle is still shown",
        },
        name: {
          label: "Name",
          input: "string",
          readonly: true,
          value: `${config.missionName.trim() || "Untitled mission"}${
            config.activeMissionId == undefined ? " (not saved)" : ""
          } · ${config.missions.length} saved`,
        },
        safe: {
          label: "Safe area",
          input: "string",
          readonly: true,
          value: m.safeClosed
            ? `${m.safeArea.length} vertices · ${formatArea(a.safeAreaM2)}`
            : m.safeArea.length > 0
              ? `drawing (${m.safeArea.length} vertices)`
              : "not set",
        },
        start: {
          label: "Start",
          input: "string",
          readonly: true,
          value: m.start ? formatLatLon(m.start) : "not set",
        },
        defaultDepthM: {
          label: "Standard depth (m)",
          input: "number",
          value: m.defaultDepthM,
          min: 0,
          max: 30,
          step: 0.5,
          precision: 1,
          help: "Depth given to every new waypoint (metres below the surface). Existing waypoints keep their own depth.",
        },
        type: {
          label: "Type",
          input: "string",
          readonly: true,
          value:
            m.type === "survey"
              ? `Survey · ${m.surveyClosed ? formatArea(a.surveyAreaM2) : "area not set"}`
              : "Waypoints",
        },
        path: {
          label: "Path",
          input: "string",
          readonly: true,
          value: `${m.path.length} waypoints · ${formatDistance(a.routeLengthM)}${m.closed ? " · loop" : ""}`,
        },
      },
    },
  };
}
