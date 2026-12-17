import { ReactElement, useEffect, useRef, useState } from "react";

import { IconPin } from "./icons";
import { TEST_SITES, TestSite } from "../sites";

type Props = {
  onGo: (site: TestSite) => void;
};

/** "Go to test site" button (right edge) with a menu of known test sites. */
export function SitesMenu({ onGo }: Props): ReactElement {
  const [open, setOpen] = useState(false);
  const rootRef = useRef<HTMLDivElement>(null);

  useEffect(() => {
    if (!open) {
      return undefined;
    }
    const onDown = (e: MouseEvent) => {
      if (rootRef.current && !rootRef.current.contains(e.target as Node)) {
        setOpen(false);
      }
    };
    document.addEventListener("mousedown", onDown);
    return () => {
      document.removeEventListener("mousedown", onDown);
    };
  }, [open]);

  return (
    <div className="mp-sites" ref={rootRef}>
      <div className="mp-group mp-sites-btn">
        <button
          className={`mp-btn${open ? " mp-btn--active" : ""}`}
          onClick={() => {
            setOpen((o) => !o);
          }}
          aria-expanded={open}
          data-tip={open ? undefined : "Go to test site"}
        >
          <IconPin />
        </button>
      </div>
      {open && (
        <div className="mp-sites-menu" role="menu">
          <div className="mp-menu-title">Go to test site</div>
          {TEST_SITES.map((s) => (
            <button
              key={s.id}
              role="menuitem"
              className="mp-site"
              onClick={() => {
                setOpen(false);
                onGo(s);
              }}
            >
              <span className="mp-site-name">{s.name}</span>
              <span className="mp-site-place">{s.place}</span>
            </button>
          ))}
        </div>
      )}
    </div>
  );
}
