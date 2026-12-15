import React, {useState} from 'react';
import Link from '@docusaurus/Link';
import Heading from '@theme/Heading';
import data from '@site/src/data/showcase.json';
import RunCard, {type Run} from './RunCard';
import Player from './Player';
import styles from './styles.module.css';

// Sections with more runs than this start collapsed.
const COLLAPSED_COUNT = 8;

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

function ShowcaseSection({section}: {section: Section}): JSX.Element {
  const [expanded, setExpanded] = useState(false);
  // Which run is open in the player, or null when it's closed.
  const [playing, setPlaying] = useState<number | null>(null);
  const collapsible = section.runs.length > COLLAPSED_COUNT;
  // Hidden runs aren't rendered at all, so their thumbnails don't load until asked for.
  const shown = collapsible && !expanded ? section.runs.slice(0, COLLAPSED_COUNT) : section.runs;
  const gridId = `${section.id}-runs`;

  return (
    <section className={styles.section}>
      <Heading as="h2" id={section.id} className={styles.heading}>
        {section.name}
        {section.years && <span className={styles.years}>{section.years}</span>}
      </Heading>
      <div className={section.even ? styles.evenGrid : styles.grid} id={gridId}>
        {shown.map((run, index) => (
          <RunCard key={`${run.video}-${index}`} run={run} big={!section.even && index === 0} onPlay={() => setPlaying(index)} />
        ))}
      </div>
      {collapsible && (
        <button
          type="button"
          className={styles.toggle}
          aria-expanded={expanded}
          aria-controls={gridId}
          onClick={() => setExpanded(!expanded)}>
          {expanded ? 'Show fewer' : `Show all ${section.runs.length} runs`}
        </button>
      )}
      {playing !== null && (
        <Player runs={section.runs} index={playing} onChange={setPlaying} onClose={() => setPlaying(null)} />
      )}
    </section>
  );
}

export default function Showcase(): JSX.Element {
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
        <ShowcaseSection key={section.id} section={section} />
      ))}
    </div>
  );
}
