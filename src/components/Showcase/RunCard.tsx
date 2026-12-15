import React, {useEffect, useRef, useState} from 'react';
import clsx from 'clsx';
import styles from './styles.module.css';

export interface Run {
  readonly video: string;
  readonly team: string;
  readonly badge?: string;
  readonly season?: string;
}

interface Props {
  readonly run: Run;
  readonly big?: boolean;
}

// A YouTube thumbnail that turns into the video when clicked.
// No YouTube iframe loads until someone asks for it, so the page stays fast.
export default function RunCard({run, big = false}: Props): JSX.Element {
  const [playing, setPlaying] = useState(false);
  const playerRef = useRef<HTMLIFrameElement>(null);
  const label = run.season ? `${run.team}, ${run.season}` : run.team;

  // The button goes away when the video starts, so keyboard focus moves to the player.
  useEffect(() => {
    if (playing) playerRef.current?.focus();
  }, [playing]);

  return (
    <div className={clsx(styles.cell, big && styles.big)}>
      {playing ? (
        <iframe
          ref={playerRef}
          className={styles.player}
          src={`https://www.youtube-nocookie.com/embed/${run.video}?autoplay=1`}
          title={`${label} run`}
          allow="autoplay; encrypted-media; picture-in-picture; fullscreen"
          allowFullScreen
        />
      ) : (
        <button type="button" className={styles.card} onClick={() => setPlaying(true)} aria-label={`Play ${label}`}>
          <img
            className={styles.thumb}
            src={`https://i.ytimg.com/vi/${run.video}/hqdefault.jpg`}
            alt=""
            loading="lazy"
            decoding="async"
          />
          {run.badge && <span className={styles.badge}>{run.badge}</span>}
          <span className={styles.play} aria-hidden="true">
            <svg viewBox="0 0 24 24" width="22" height="22">
              <path d="M8 5v14l11-7z" fill="currentColor" />
            </svg>
          </span>
          <span className={styles.caption}>
            <span className={styles.team}>{run.team}</span>
            {run.season && <span className={styles.season}>{run.season}</span>}
          </span>
        </button>
      )}
    </div>
  );
}
