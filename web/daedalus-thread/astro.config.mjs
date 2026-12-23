// @ts-check
import { defineConfig } from 'astro/config';
import starlight from '@astrojs/starlight';
import remarkMath from 'remark-math';
import rehypeKatex from 'rehype-katex';
import mermaid from 'astro-mermaid';

// https://astro.build/config
export default defineConfig({
	site: 'https://digital-transformation-center.github.io',
	base: '/daedalus-thread',
	markdown: {
		remarkPlugins: [remarkMath],
		rehypePlugins: [rehypeKatex],
	},
	integrations: [
		mermaid(),
		starlight({
			customCss: [
				'katex/dist/katex.min.css',
				'./src/styles/monochrome.css',
			],
			title: 'Daedalus Thread',
			logo: {
				light: './src/assets/daedalus_full.svg',
				dark: './src/assets/daedalus_full_dark.svg',
				replacesTitle: true,
			},
			social: [{ icon: 'github', label: 'GitHub', href: 'https://github.com/Digital-Transformation-Center/daedalus-thread' }],
			components: {
				Hero: './src/components/Hero.astro',
			},
			sidebar: [
				{
					label: 'Interactive Tools',
					items: [
						{ label: 'Daedalus Studio', link: '/studio/' },
						{ label: '1. Wing Design', link: '/configurator/' },
						{ label: '2. Pre-Flight Balance', link: '/performance/' },
						{ label: '3. 3D Flight Simulator', link: '/simulator/' },
					],
				},
				{
					label: 'About',
					collapsed: true,
					items: [
						{ label: 'Project Overview', slug: 'about/overview' },
						{ label: 'Digital Thread Architecture', slug: 'about/digital-thread' },
					],
				},
				{
					label: 'Roadmap',
					collapsed: true,
					items: [
						{ label: 'Project Phases', slug: 'roadmap/phases' },
						{ label: 'Milestones', slug: 'roadmap/milestones' },
					],
				},
				{
					label: 'Guides',
					collapsed: true,
					items: [
						{ label: 'Phase 1 Pipeline', slug: 'guides/phase-1-pipeline' },
					],
				},
				{
					label: 'Downloads',
					collapsed: true,
					items: [
						{ label: 'Open Source Assets', slug: 'downloads/open-source-assets' },
					],
				},
				{
					label: 'Research',
					collapsed: true,
					items: [
						{ label: 'Case Studies', slug: 'research/case-studies' },
					],
				},
				{
					label: 'Project Updates',
					collapsed: true,
					items: [
						{ label: 'Project Updates', slug: 'updates' },
					],
				},
			],
		}),
	],
});
