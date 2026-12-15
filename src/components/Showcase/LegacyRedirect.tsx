import React, {useEffect} from 'react';
import Head from '@docusaurus/Head';
import useBaseUrl from '@docusaurus/useBaseUrl';

// The Showcase used to be one page per season. Those old URLs land here and
// go to the matching section of the single Showcase page.
export default function LegacyRedirect({section}: {section: string}): JSX.Element {
  const target = `${useBaseUrl('/community/category/showcase')}#${section}`;

  // A full page load, so the browser itself scrolls to the section.
  useEffect(() => {
    window.location.replace(target);
  }, [target]);

  return (
    <>
      <Head>
        <meta httpEquiv="refresh" content={`0; url=${target}`} />
        <meta name="robots" content="noindex" />
        <link rel="canonical" href={target} />
      </Head>
      <p style={{padding: '2rem'}}>
        The Showcase moved. <a href={target}>Go to the Showcase</a>.
      </p>
    </>
  );
}
