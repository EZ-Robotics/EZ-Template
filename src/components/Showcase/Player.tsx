import React, {useEffect, useRef} from 'react';
import {type Run, runLabel} from './RunCard';
import styles from './styles.module.css';

// A run, with the section it's shown in and its place in that section.
export interface PlaylistRun {
  readonly run: Run;
  readonly section: string;
  readonly index: number;
  readonly count: number;
}

interface Props {
  readonly runs: readonly PlaylistRun[];
  readonly position: number;
  readonly onChange: (position: number) => void;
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

// The large player over the page, with buttons to step through every run on the page, across sections.
// A card is too small to watch in, because YouTube's own buttons and title cover most of it.
export default function Player({runs, position, onChange, onClose}: Props): JSX.Element {
  const dialogRef = useRef<HTMLDialogElement>(null);
  const {run, section, index, count} = runs[position];
  const hasPrevious = position > 0;
  const hasNext = position < runs.length - 1;

  // showModal() would focus Close, and Safari outlines a button focused that way even after a tap. Focus the dialog itself.
  useEffect(() => {
    dialogRef.current?.showModal();
    dialogRef.current?.focus();
  }, []);

  // Arrow keys only reach the page while focus is outside the video. Once the video is clicked, YouTube gets them.
  const onKeyDown = (event: React.KeyboardEvent) => {
    if (event.key === 'ArrowLeft' && hasPrevious) onChange(position - 1);
    if (event.key === 'ArrowRight' && hasNext) onChange(position + 1);
  };

  return (
    // Closing removes the iframe, which stops the video. A click on the dark area outside the player lands on the dialog itself.
    <dialog
      ref={dialogRef}
      tabIndex={-1}
      className={styles.dialog}
      aria-label={`${runLabel(run)} run`}
      onClose={onClose}
      onKeyDown={onKeyDown}
      onClick={(event) => event.target === dialogRef.current && dialogRef.current?.close()}>
      <div className={styles.playerBar}>
        <span className={styles.playerTitle}>
          <strong>{run.team}</strong>
          {run.season && ` ${run.season}`}
          <span className={styles.playerSection}>{section}</span>
          <span className={styles.playerCount}>
            {index + 1} of {count}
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
          onClick={() => onChange(position - 1)}
          disabled={!hasPrevious}
          aria-label="Previous run">
          <Arrow direction="left" />
        </button>
        <iframe
          // A new key loads the next video fresh, so it starts playing on its own.
          key={position}
          className={styles.player}
          src={`https://www.youtube-nocookie.com/embed/${run.video}?autoplay=1&rel=0&playsinline=1`}
          title={`${runLabel(run)} run`}
          allow="autoplay; encrypted-media; picture-in-picture; fullscreen"
          allowFullScreen
        />
        <button
          type="button"
          className={`${styles.step} ${styles.next}`}
          onClick={() => onChange(position + 1)}
          disabled={!hasNext}
          aria-label="Next run">
          <Arrow direction="right" />
        </button>
      </div>
    </dialog>
  );
}
