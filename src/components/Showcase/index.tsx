import React, {useState} from 'react';
import Link from '@docusaurus/Link';
import Heading from '@theme/Heading';
import data from '@site/src/data/showcase.json';
import RunCard, {type Run} from './RunCard';
import Player, {type PlaylistRun} from './Player';
import styles from './styles.module.css';

interface Section {
  readonly id: string;
  readonly name: string;
  readonly years?: string;
  readonly runs: readonly Run[];
  // Every card the same size, with no big first card.
  readonly even?: boolean;
}

// "High Stakes" becomes "high-stakes". Old Showcase URLs redirect to these ids.
function sectionId(name: string): string {
  return name.toLowerCase().replace(/[^a-z0-9]+/g, '-');
}

const SECTIONS: Section[] = [
  {id: 'hall-of-fame', name: 'Hall of Fame', runs: data.hallOfFame, even: true},
  ...data.seasons
    .filter((season) => season.runs.length > 0)
    .map((season) => ({id: sectionId(season.name), name: season.name, years: season.years, runs: season.runs})),
];

// Every run on the page, in page order, so the player can step from one section into the next.
const PLAYLIST: PlaylistRun[] = SECTIONS.flatMap((section) =>
  section.runs.map((run, index) => ({run, section: section.name, index, count: section.runs.length})),
);

function ShowcaseSection({section, onPlay}: {section: Section; onPlay: (index: number) => void}): JSX.Element {
  return (
    <section className={styles.section}>
      <Heading as="h2" id={section.id} className={styles.heading}>
        {section.name}
        {section.years && <span className={styles.years}>{section.years}</span>}
      </Heading>
      <div className={section.even ? styles.evenGrid : styles.grid}>
        {section.runs.map((run, index) => (
          <RunCard key={`${run.video}-${index}`} run={run} big={!section.even && index === 0} onPlay={() => onPlay(index)} />
        ))}
      </div>
    </section>
  );
}

export default function Showcase(): JSX.Element {
  // The open run's position in PLAYLIST, or null when the player is closed. A video ID isn't enough,
  // because the same video can be in both the Hall of Fame and its season.
  const [playing, setPlaying] = useState<number | null>(null);

  return (
    <div className={styles.showcase}>
      <p>Cool autons teams have made with EZ-Template.</p>
      <nav className={styles.jumps} aria-label="Showcase sections">
        {SECTIONS.map((section) => (
          <Link key={section.id} className={styles.jump} to={`#${section.id}`}>
            {section.name}
          </Link>
        ))}
      </nav>
      {SECTIONS.map((section) => (
        <ShowcaseSection
          key={section.id}
          section={section}
          onPlay={(index) => setPlaying(PLAYLIST.findIndex((entry) => entry.section === section.name && entry.index === index))}
        />
      ))}
      {playing !== null && <Player runs={PLAYLIST} position={playing} onChange={setPlaying} onClose={() => setPlaying(null)} />}
    </div>
  );
}
