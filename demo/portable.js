// Reviewer sites serve HTML in an opaque origin. Classic scripts work there,
// while fetch(), URL-based module imports and a nested HTML response do not.
(() => {
  const directory = new URL('packed/', document.currentScript.src);
  function scriptData(name) {
    return new Promise((resolve, reject) => {
      const script = document.createElement('script');
      script.src = new URL(name, directory);
      script.onload = script.onerror = () => {
        script.remove();
        if (script.data) resolve(script.data);
        else reject(Error('Could not load ' + name + '. Reload the demo to retry.'));
      };
      document.head.append(script);
    });
  }

  async function readFiles(groups, progress) {
    const pending = groups.flatMap(({ parts }) => parts);
    const count = pending.length;
    const bytes = new Map();
    async function download() {
      while (pending.length) {
        const part = pending.shift();
        let data;
        try {
          data = await scriptData(part);
        } catch {
          await new Promise((resolve) => setTimeout(resolve, 1200));
          data = await scriptData(part);
        }
        const raw = atob(data);
        const array = new Uint8Array(raw.length);
        for (let i = 0; i < raw.length; i++) array[i] = raw.charCodeAt(i);
        bytes.set(part, array);
        progress('Loading simulator and policy · ' + bytes.size + ' / ' + count);
      }
    }
    await Promise.all(Array.from({ length: 4 }, download));
    const files = {};
    for (const group of groups) {
      const blob = new Blob(group.parts.map((part) => bytes.get(part)));
      const stream = blob.stream().pipeThrough(new DecompressionStream('gzip'));
      const buffer = await new Response(stream).arrayBuffer();
      let offset = 0;
      for (const [file, length] of Object.entries(group.files)) {
        files[file] = new Uint8Array(buffer, offset, length);
        offset += length;
      }
      if (offset !== buffer.byteLength) throw Error('Incomplete simulation assets. Reload the demo.');
    }
    return files;
  }

  // Resolve the static relative imports in this project's acyclic module graph.
  // Reuse each URL so that Three.js and the controllers have a single instance.
  function loadModule(files, entry) {
    const urls = new Map();
    function url(name) {
      if (!urls.has(name)) {
        const dir = name.slice(0, name.lastIndexOf('/') + 1);
        const code = new TextDecoder().decode(files[name]).replace(
          /(\bfrom\s*['"])\.\/([^'"?]+)(?:\?[^'"]*)?(['"])/g,
          (_, prefix, relative, quote) => prefix + url(dir + relative) + quote,
        );
        urls.set(name, URL.createObjectURL(new Blob([code], { type: 'text/javascript' })));
      }
      return urls.get(name);
    }
    return import(url(entry));
  }

  // A classic worker can start from a Blob even when a module worker's initial
  // CORS request would be rejected. Create the imported URLs inside its realm.
  function workerMain() {
    self.onmessage = ({ data }) => {
      self.onmessage = null;
      self.demoBundle = data;
      loadModule(data.files, 'simulation.js').catch((e) => postMessage({ error: e.message }));
    };
  }

  document.currentScript.loadScene = async (mode, progress) => {
    const { groups } = await scriptData('manifest.js?rev=4');
    const names = ['runtime', mode];
    if (mode !== 'franka') names.push('g1');
    if (mode === 'single' || mode === 'desktop') names.push('dex');
    if (mode === 'desktop' || mode === 'franka') names.push('table');
    const files = await readFiles(names.map((name) => groups[name]), progress);
    progress('Starting MuJoCo and the policy…');
    const { openSimulator } = await loadModule(files, 'browser.js');
    const objects = files['dex3-objects.bin.gz'];
    delete files['dex3-objects.bin.gz'];
    return {
      openSimulator,
      bundle: {
        objects,
        startWorker() {
          const blob = new Blob([loadModule.toString(), '\n(', workerMain.toString(), ')();'], {
            type: 'text/javascript',
          });
          const url = URL.createObjectURL(blob);
          const worker = new Worker(url);
          URL.revokeObjectURL(url);
          const params = new URLSearchParams({ scene: mode });
          const start = new URLSearchParams(location.search).get('start');
          if (mode === 'franka' && start) params.set('start', start);
          worker.postMessage({ search: params.toString(), files });
          return worker;
        },
      },
    };
  };
})();
