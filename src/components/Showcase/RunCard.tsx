import React from 'react';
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
  readonly onPlay: () => void;
}

export function runLabel(run: Run): string {
  return run.season ? `${run.team}, ${run.season}` : run.team;
}

// A YouTube thumbnail. Clicking it opens the run in the large player.
export default function RunCard({run, big = false, onPlay}: Props): JSX.Element {
  return (
    <div className={clsx(styles.cell, big && styles.big)}>
      <button type="button" className={styles.card} onClick={onPlay} aria-label={`Play ${runLabel(run)}`}>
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
    </div>
  );
}
