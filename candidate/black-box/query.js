import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const data = JSON.parse(fs.readFileSync(path.join(__dirname, 'handover.json'), 'utf8'));

const filter = (process.argv[2] || 'all').toLowerCase();
console.log(`=== ${data.system} Black Box Handover (${data.generatedAt}) ===\n`);

if (filter === 'all' || filter === 'verified') {
  console.log('--- VERIFIED FACTS ---');
  for (const item of data.verifiedFacts) {
    console.log(`[${item.id}] ${item.topic}: ${item.fact} (${item.citations.join(', ')})`);
  }
  console.log('');
}

if (filter === 'all' || filter === 'debunked' || filter === 'false') {
  console.log('--- OUTDATED / CONTRADICTED CLAIMS ---');
  for (const item of data.outdatedOrFalseClaims) {
    console.log(`[${item.id} | ${item.status}] (${item.source}) Claim: "${item.claim}" -> Reality: ${item.reality}`);
  }
  console.log('');
}

if (filter === 'all' || filter === 'next') {
  console.log('--- NEXT ACTIONS ---');
  data.nextActions.forEach((a, i) => console.log(`${i + 1}. ${a}`));
}