export const projectPreset=Object.freeze({
 service:'3ffe9822-a49a-44df-9516-42bf0a4a50de',
 command:'808462d3-407b-47b1-8815-c5f660117efc',
 state:'',format:'hex',all:false,red:'FF 00 00',green:'00 FF 00',blue:'00 00 FF',off:'00 00 00'
});
export const keys=['red','green','blue','off'];
export function uuid(value){
 const s=value.trim().toLowerCase();
 if(/^[a-f0-9]{4}$/.test(s))return '0000'+s+'-0000-1000-8000-00805f9b34fb';
 if(/^[a-f0-9]{8}$/.test(s))return s+'-0000-1000-8000-00805f9b34fb';
 if(/^[a-f0-9]{8}(?:-[a-f0-9]{4}){3}-[a-f0-9]{12}$/.test(s))return s;
 throw new Error('Перевір UUID: потрібні 4 або 8 hex-цифр чи повний UUID.');
}
export const hex=bytes=>Array.from(bytes,b=>b.toString(16).padStart(2,'0')).join(' ');
export function encode(s,format){
 if(!s.trim())throw new Error('Заповни значення всіх чотирьох команд.');
 if(format==='text')return new TextEncoder().encode(s);
 const raw=s.trim().replace(/[\s,:-]+/g,'');
 if(!/^(?:[a-f0-9]{2})+$/i.test(raw))throw new Error('Hex-команда має містити цілі байти, наприклад 01 FF.');
 return Uint8Array.from(raw.match(/../g),v=>parseInt(v,16));
}
export function profile(source){
 const service=uuid(source.service), command=uuid(source.command), state=source.state.trim()?uuid(source.state):command;
 const values=Object.fromEntries(keys.map(k=>[k,encode(source[k],source.format)]));
 if(Object.values(values).some(v=>v.length>64))throw new Error('Значення команд мають бути не довші за 64 байти.');
 if(new Set(Object.values(values).map(hex)).size!==4)throw new Error('Для кожного кольору потрібне відмінне значення.');
 return {service,command,state,values,all:source.all===true};
}
export function decode(view,values){
 const got=hex(new Uint8Array(view.buffer,view.byteOffset,view.byteLength));
 return keys.find(k=>hex(values[k])===got)??null;
}
export function connectOptions(p){
 if(p.all)return {acceptAllDevices:true,optionalServices:[p.service]};
 if(p.service===projectPreset.service)return {filters:[{name:'RGB_Strip'}],optionalServices:[p.service]};
 return {filters:[{services:[p.service]}]};
}
export async function write(ch,bytes){
 if(ch.properties.write&&typeof ch.writeValueWithResponse==='function')return ch.writeValueWithResponse(bytes);
 if(ch.properties.writeWithoutResponse&&typeof ch.writeValueWithoutResponse==='function')return ch.writeValueWithoutResponse(bytes);
 if((ch.properties.write||ch.properties.writeWithoutResponse)&&typeof ch.writeValue==='function')return ch.writeValue(bytes);
 throw new Error('Ця характеристика не приймає запис. Перевір UUID команд.');
}
