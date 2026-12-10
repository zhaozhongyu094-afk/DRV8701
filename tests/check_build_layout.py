#!/usr/bin/env python3
"""Check both toolchains reserve parameter pages and GNU images have valid vectors."""
from pathlib import Path
import re
import struct
import xml.etree.ElementTree as ET
from elftools.elf.elffile import ELFFile

ROOT=Path(__file__).resolve().parents[1]
FLASH_START=0x08000000
PARAMETER_START=0x0800F800
RAM_START,RAM_END=0x20000000,0x20005000

def vectors(source,gnu):
    text=source.read_text()
    if gnu:
        body=text.split('g_pfnVectors:',1)[1].split('.size g_pfnVectors',1)[0]
        return re.findall(r'\s*\.word\s+(\w+)',body)
    body=text.split('__Vectors       DCD',1)[1].split('__Vectors_End',1)[0]
    return ['__initial_sp']+re.findall(r'\bDCD\s+(\w+)',body)

gnu_vectors=vectors(ROOT/'Shared/startup_stm32f103xb_gcc.S',True)
assert len(gnu_vectors)==59, len(gnu_vectors)
for target,name,startup in [
    ('car','DRV8701_F103','startup_stm32f103xb_keil.s'),
    ('handheld','Handheld_F103','startup_stm32f103xb.s')]:
    directory=ROOT/name
    tree=ET.parse(directory/(name+'.uvprojx'))
    assert tree.findtext('.//Cads/EnumInt')=='1',name+': integer enum ABI required'
    linker=tree.find('.//LDads')
    assert linker.findtext('useFile')=='1',name+': Keil must use explicit scatter file'
    scatter=directory/linker.findtext('ScatterFile').replace('\\','/')
    text=scatter.read_text()
    assert re.search(r'LR_IROM1\s+0x08000000\s+0x0*F800\b',text,re.I),name
    assert re.search(r'ER_IROM1\s+0x08000000\s+0x0*F800\b',text,re.I),name
    assert vectors(directory/'startup'/startup,False)[1:]==gnu_vectors[1:],name+': vector order mismatch'
    ld=(directory/'linker'/(name+'_FLASH.ld')).read_text()
    keil_stack=int(re.search(r'Stack_Size\s+EQU\s+(0x[0-9A-Fa-f]+)',(directory/'startup'/startup).read_text()).group(1),16)
    gcc_stack=int(re.search(r'_Min_Stack_Size\s*=\s*(0x[0-9A-Fa-f]+)',ld).group(1),16)
    assert keil_stack==gcc_stack and gcc_stack>=0x1000,name+': stack reserve mismatch or insufficient margin'
    assert re.search(r'FLASH\s*\(rx\).*ORIGIN\s*=\s*0x08000000,\s*LENGTH\s*=\s*62K',ld),name
    assert re.search(r'RAM\s*\(xrw\).*ORIGIN\s*=\s*0x20000000,\s*LENGTH\s*=\s*20K',ld),name
    for item in tree.findall('.//FilePath'):
        assert (directory/item.text.replace('\\','/')).resolve().exists(),item.text
    artifact=ROOT/'build'/target/(name+'.elf')
    with artifact.open('rb') as stream:
        elf=ELFFile(stream)
        data=elf.get_section_by_name('.isr_vector').data()
        sp,reset=struct.unpack_from('<II',data)
        assert len(data)==4*len(gnu_vectors)
        assert sp==RAM_END and sp%8==0
        assert reset&1 and FLASH_START<=reset<PARAMETER_START
        assert (elf.header.e_entry|1)==reset
        for segment in elf.iter_segments():
            if segment['p_type']!='PT_LOAD':continue
            start=segment['p_paddr'];end=start+segment['p_filesz']
            if FLASH_START<=start<FLASH_START+65536:
                assert end<=PARAMETER_START,(name,hex(start),hex(end))
            run=segment['p_vaddr'];end_run=run+segment['p_memsz']
            if RAM_START<=run<RAM_END:
                assert end_run<=RAM_END,(name,hex(run),hex(end_run))
        symbols={symbol.name:symbol['st_value'] for symbol in elf.get_section_by_name('.symtab').iter_symbols()}
        for begin,end in [('_sdata','_edata'),('_sbss','_ebss')]:
            assert symbols[begin]%4==symbols[end]%4==0
            assert RAM_START<=symbols[begin]<=symbols[end]<RAM_END
        print('PASS',target,'GNU vectors/load bounds and Keil/GNU protected Flash pages')
