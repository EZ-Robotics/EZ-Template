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

// A YouTube thumbnail that opens the video in a large player over the page.
// A card is too small to watch in, because YouTube's own buttons and title cover most of it.
// No YouTube iframe loads until someone asks for it, so the page stays fast.
export default function RunCard({run, big = false}: Props): JSX.Element {
  const [playing, setPlaying] = useState(false);
  const dialogRef = useRef<HTMLDialogElement>(null);
  const label = run.season ? `${run.team}, ${run.season}` : run.team;

  useEffect(() => {
    if (playing) dialogRef.current?.showModal();
  }, [playing]);

  return (
    <div className={clsx(styles.cell, big && styles.big)}>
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
      {playing && (
        // Closing removes the iframe, which stops the video. A click on the dark area outside the player lands on the dialog itself.
        <dialog
          ref={dialogRef}
          className={styles.dialog}
          aria-label={`${label} run`}
          onClose={() => setPlaying(false)}
          onClick={(event) => event.target === dialogRef.current && dialogRef.current?.close()}>
          <button type="button" className={styles.close} onClick={() => dialogRef.current?.close()}>
            Close
          </button>
          <iframe
            className={styles.player}
            src={`https://www.youtube-nocookie.com/embed/${run.video}?autoplay=1&rel=0`}
            title={`${label} run`}
            allow="autoplay; encrypted-media; picture-in-picture; fullscreen"
            allowFullScreen
          />
        </dialog>
      )}
    </div>
  );
}
