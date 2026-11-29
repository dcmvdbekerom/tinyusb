# -*- coding: utf-8 -*-
"""
Created on Sun Oct 11 13:58:39 2026

@author: dcmvd
"""

import numpy as np


nTaps = 20
M = 4
nSamplesOut = 20
nSamplesIn = nSamplesOut * M
nWrap = nTaps // M - 1


#__SMLALD 
#__attribute__((section(".ccmram")))
for i in range(0, nWrap):
    
    
    print(f'========\ni={i-nWrap:d}\n--------')
    
    ix = 0
    ib = nTaps - (i+1)*M
    
    for j in range(0, i+1):
        
        #pragma unroll
        for k in range(0,M):
            print(f'{ix:3d}, {ib:3d}')
            ix += 1
            ib += 1

    print('--------')
    
    ix = nSamplesIn - nTaps + (i+1)*M
    ib = 0
    
    for j in range(0, nWrap - i):
        
        #pragma unroll
        for k in range(0,M):
            print(f'{ix:3d}, {ib:3d}')
            ix += 1
            ib += 1

    print('========\n')

#%%

for i in range(nSamplesOut - nWrap):
    
    print(f'========\ni={i:d}\n--------')
    
    ix = i*M
    ib = 0
    
    #pragma unroll
    for k in range(0, nTaps):
        print(f'{ix:3d}, {ib:3d}')
        ib += 1
        ix += 1

    print('========\n')

