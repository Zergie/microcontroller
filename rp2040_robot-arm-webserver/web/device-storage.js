const keys = ['scout-saved-positions-v1','scout-cartesian-calibration'];
const encoder = new TextEncoder(), decoder = new TextDecoder('utf-8',{fatal:true});
const decode = hex => hex === null ? null : decoder.decode(Uint8Array.from(hex.match(/../g)||[],pair=>parseInt(pair,16)));
export async function createDeviceStorage(request = async (path,method='GET') => {
  const response = await fetch(path,{method,cache:'no-store',signal:AbortSignal.timeout(5000)});
  if(!response.ok)throw Error(response.status===409?'Device data changed or another save is active. Reload and try again.':'Device storage request failed.');
  return response.json();
}) {
  let snapshot = await request('/api/arm/storage.json');
  let writing = false;
  return {
    getItem(key) { return decode(snapshot.values[keys.indexOf(key)]); },
    async setItem(key,value) {
      if(writing)throw Error('A device save is already in progress.');
      const index=keys.indexOf(key), bytes=encoder.encode(value);
      if(index<0||bytes.length>(index?1000:11000))throw Error('Device storage capacity exceeded.');
      writing=true;
      try {
        const token=crypto.getRandomValues(new Uint32Array(1))[0];
        await request(`/api/arm/storage/begin/${index}/${bytes.length}/${snapshot.revision}/${token}`,'POST');
        for(let offset=0;offset<bytes.length;offset+=80) {
          const hex=Array.from(bytes.slice(offset,offset+80),v=>v.toString(16).padStart(2,'0')).join('');
          await request(`/api/arm/storage/part/${token}/${offset}/${hex}`,'POST');
        }
        snapshot=await request(`/api/arm/storage/save/${token}`,'POST');
        if(decode(snapshot.values[index])!==value)throw Error('Device storage verification failed.');
      } finally { writing=false; }
    },
  };
}
