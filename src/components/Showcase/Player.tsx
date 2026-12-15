import React, {useEffect, useRef} from 'react';
import {type Run, runLabel} from './RunCard';
import styles from './styles.module.css';

interface Props {
  readonly runs: readonly Run[];
  readonly index: number;
  readonly onChange: (index: number) => void;
  readonly onClose: () => void;
}

function Arrow({direction}: {direction: 'left' | 'right'}): JSX.Element {
  const path = direction === 'left' ? 'M15 5l-7 7 7 7' : 'M9 5l7 7-7 7';
  return (
    <svg viewBox="0 0 24 24" width="22" height="22" aria-hidden="true">
      <path d={path} fill="none" stroke="currentColor" strokeWidth="2.5" strokeLinecap="round" strokeLinejoin="round" />
    </svg>
  );
}

// The large player over the page, with buttons to step through the section's runs.
// A card is too small to watch in, because YouTube's own buttons and title cover most of it.
export default function Player({runs, index, onChange, onClose}: Props): JSX.Element {
  const dialogRef = useRef<HTMLDialogElement>(null);
  const run = runs[index];
  const hasPrevious = index > 0;
  const hasNext = index < runs.length - 1;

  useEffect(() => {
    dialogRef.current?.showModal();
  }, []);

  // Arrow keys only reach the page while focus is outside the video. Once the video is clicked, YouTube gets them.
  const onKeyDown = (event: React.KeyboardEvent) => {
    if (event.key === 'ArrowLeft' && hasPrevious) onChange(index - 1);
    if (event.key === 'ArrowRight' && hasNext) onChange(index + 1);
  };

  return (
    // Closing removes the iframe, which stops the video. A click on the dark area outside the player lands on the dialog itself.
    <dialog
      ref={dialogRef}
      className={styles.dialog}
      aria-label={`${runLabel(run)} run`}
      onClose={onClose}
      onKeyDown={onKeyDown}
      onClick={(event) => event.target === dialogRef.current && dialogRef.current?.close()}>
      <div className={styles.playerBar}>
        <span className={styles.playerTitle}>
          <strong>{run.team}</strong>
          {run.season && ` ${run.season}`}
          <span className={styles.playerCount}>
            {index + 1} of {runs.length}
          </span>
        </span>
        <button type="button" className={styles.close} onClick={() => dialogRef.current?.close()}>
          Close
        </button>
      </div>
      <div className={styles.stage}>
        <button
          type="button"
          className={`${styles.step} ${styles.previous}`}
          onClick={() => onChange(index - 1)}
          disabled={!hasPrevious}
          aria-label="Previous run">
          <Arrow direction="left" />
        </button>
        <iframe
          // A new key loads the next video fresh, so it starts playing on its own.
          key={`${run.video}-${index}`}
          className={styles.player}
          src={`https://www.youtube-nocookie.com/embed/${run.video}?autoplay=1&rel=0`}
          title={`${runLabel(run)} run`}
          allow="autoplay; encrypted-media; picture-in-picture; fullscreen"
          allowFullScreen
        />
        <button
          type="button"
          className={`${styles.step} ${styles.next}`}
          onClick={() => onChange(index + 1)}
          disabled={!hasNext}
          aria-label="Next run">
          <Arrow direction="right" />
        </button>
      </div>
    </dialog>
  );
}
